// ROS2-native BT plugin: RosOdomSettled (self-contained /odom velocity subscriber).
// Can be loaded directly into Nav2 bt_navigator via plugin_lib_names (odom_io_bt in LD_LIBRARY_PATH).
// Fail-closed safety: if odometry is missing or stale (older than stale_ms), NEVER treats robot as stationary!
#include <behaviortree_cpp_v3/action_node.h>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

namespace spark_bt {

static uint64_t mono_ms() {
    struct timespec ts;
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000ULL + static_cast<uint64_t>(ts.tv_nsec) / 1000000ULL;
}

struct OdomSample {
    double vx = 0.0, vy = 0.0, wz = 0.0;
    uint64_t recv_ms = 0;
    bool ever = false;
};

class OdomHub {
public:
    static OdomHub& instance() {
        static OdomHub* inst = new OdomHub();  // leak-on-exit: no static destructor join/crash at process exit
        return *inst;
    }

    void ensure_sub(const std::string& topic) {
        std::lock_guard<std::mutex> lk(mu_);
        if (topics_.find(topic) != topics_.end()) return;
        if (!rclcpp::ok()) {
            // rcl requires argv==nullptr when argc==0 ("argc is <= 0, but argv is not NULL" otherwise)
            int argc = 0;
            rclcpp::init(argc, nullptr);
        }
        if (!node_) {
            rclcpp::NodeOptions opts;
            node_ = std::make_shared<rclcpp::Node>("bt_odom_settled_hub", opts);
            exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
            exec_->add_node(node_);
            std::thread t([this]() {
                try {
                    exec_->spin();
                } catch (...) {
                }
            });
            t.detach();
            // Give executor a moment to start spinning
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        auto qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort().durability_volatile();
        auto sub = node_->create_subscription<nav_msgs::msg::Odometry>(
            topic, qos, [this, topic](const nav_msgs::msg::Odometry::SharedPtr m) {
                std::lock_guard<std::mutex> lk2(mu_);
                auto& s = topics_[topic].sample;
                s.vx = m->twist.twist.linear.x;
                s.vy = m->twist.twist.linear.y;
                s.wz = m->twist.twist.angular.z;
                s.recv_ms = mono_ms();
                s.ever = true;
            });
        topics_[topic].sub = sub;  // MUST keep subscription shared_ptr alive!
    }

    OdomSample get(const std::string& topic) {
        std::lock_guard<std::mutex> lk(mu_);
        auto it = topics_.find(topic);
        return (it == topics_.end()) ? OdomSample{} : it->second.sample;
    }

private:
    struct Entry {
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub;
        OdomSample sample;
    };
    std::mutex mu_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::executors::SingleThreadedExecutor::SharedPtr exec_;
    std::map<std::string, Entry> topics_;
};

class RosOdomSettled : public BT::StatefulActionNode {
public:
    RosOdomSettled(const std::string& name, const BT::NodeConfiguration& config)
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>("odom_topic", "/odom", "ROS2 Odometry topic"),
                BT::InputPort<double>("max_lin_vel", 0.03, "Max linear speed XY m/s for settled"),
                BT::InputPort<double>("max_ang_vel", 0.06, "Max angular speed Z rad/s for settled"),
                BT::InputPort<int>("dwell_ms", 350, "Continuous settled duration required (ms)"),
                BT::InputPort<int>("timeout_ms", 8000, "Max total wait time (ms)"),
                BT::InputPort<int>("stale_ms", 250, "Max age of last odom message (ms); older resets dwell (keep < dwell_ms for fail-safe)"),
                BT::OutputPort<double>("out_vx", "Current linear speed magnitude m/s"),
                BT::OutputPort<double>("out_wz", "Current angular speed rad/s"),
                BT::OutputPort<double>("out_wait_ms", "Total wait time ms"),
                BT::OutputPort<double>("odom_age_ms", "Age of last odom msg ms")};
    }

    BT::NodeStatus onStart() override {
        getInput("odom_topic", topic_);
        getInput("max_lin_vel", max_lin_v_);
        getInput("max_ang_vel", max_ang_v_);
        getInput("dwell_ms", dwell_ms_);
        getInput("timeout_ms", timeout_ms_);
        getInput("stale_ms", stale_ms_);
        OdomHub::instance().ensure_sub(topic_);
        t0_ms_ = mono_ms();
        dwell_start_ms_ = 0;
        in_dwell_ = false;
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        OdomSample s = OdomHub::instance().get(topic_);
        uint64_t now = mono_ms();
        double total_ms = static_cast<double>(now - t0_ms_);
        double age_ms = s.ever ? static_cast<double>(now - s.recv_ms) : 1e9;
        setOutput("odom_age_ms", age_ms);

        if (s.ever && age_ms <= static_cast<double>(stale_ms_)) {
            double lin_v = std::hypot(s.vx, s.vy);
            double ang_v = std::abs(s.wz);
            setOutput("out_vx", lin_v);
            setOutput("out_wz", ang_v);
            if (lin_v <= max_lin_v_ && ang_v <= max_ang_v_) {
                if (!in_dwell_) {
                    in_dwell_ = true;
                    dwell_start_ms_ = now;
                }
                if (now - dwell_start_ms_ >= static_cast<uint64_t>(std::max(0, dwell_ms_))) {
                    setOutput("out_wait_ms", total_ms);
                    return BT::NodeStatus::SUCCESS;
                }
            } else {
                in_dwell_ = false;
            }
        } else {
            in_dwell_ = false;
        }

        if (total_ms >= static_cast<double>(timeout_ms_)) {
            setOutput("out_wait_ms", total_ms);
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {}

private:
    std::string topic_ = "/odom";
    double max_lin_v_ = 0.03, max_ang_v_ = 0.06;
    int dwell_ms_ = 350, timeout_ms_ = 8000, stale_ms_ = 600;
    uint64_t t0_ms_ = 0, dwell_start_ms_ = 0;
    bool in_dwell_ = false;
};

// Build a geometry_msgs/PoseStamped from numeric ports so one BT inside bt_navigator can visit multiple named waypoints.
class SetMapGoalPose : public BT::SyncActionNode {
public:
    SetMapGoalPose(const std::string& name, const BT::NodeConfiguration& config) : BT::SyncActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("x", 0.0, "Goal X (m)"),
                BT::InputPort<double>("y", 0.0, "Goal Y (m)"),
                BT::InputPort<double>("yaw", 0.0, "Goal yaw (rad)"),
                BT::InputPort<std::string>("frame_id", "map", "Frame id"),
                BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose", "Goal PoseStamped output")};
    }

    BT::NodeStatus tick() override {
        double x = 0.0, y = 0.0, yaw = 0.0;
        std::string frame = "map";
        getInput("x", x);
        getInput("y", y);
        getInput("yaw", yaw);
        getInput("frame_id", frame);
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = frame;
        p.pose.position.x = x;
        p.pose.position.y = y;
        p.pose.position.z = 0.0;
        p.pose.orientation.z = std::sin(yaw * 0.5);
        p.pose.orientation.w = std::cos(yaw * 0.5);
        setOutput("pose", p);
        return BT::NodeStatus::SUCCESS;
    }
};

}  // namespace spark_bt

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<spark_bt::RosOdomSettled>("RosOdomSettled");
    factory.registerNodeType<spark_bt::SetMapGoalPose>("SetMapGoalPose");
}
