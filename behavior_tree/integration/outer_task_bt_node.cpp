// Outer task-level BehaviorTree runner integrating REAL ROS2 Nav2 actions (in isolated domain) + custom arm plugins.
// Uses rclcpp_action client to talk to bt_navigator /navigate_to_pose inside ROS_DOMAIN_ID=77 (isolated sim).
#include <behaviortree_cpp_v3/action_node.h>
#include <behaviortree_cpp_v3/bt_factory.h>

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <unistd.h>
#include <mutex>
#include <thread>

using NavToPose = nav2_msgs::action::NavigateToPose;

// Global ROS node context shared by ROS BT nodes (spun by background executor thread for non-blocking callbacks)
static std::shared_ptr<rclcpp::Node> g_ros_node;
static std::shared_ptr<rclcpp_action::Client<NavToPose>> g_nav_client;

// Odometry state updated by subscription
static std::mutex g_odom_mtx;
static double g_odom_vx = 0.0, g_odom_wz = 0.0, g_odom_x = 0.0, g_odom_y = 0.0;
static std::shared_ptr<void> g_odom_sub_keepalive;
static std::atomic<int> g_odom_cb_count{0};

class RosNavToPose : public BT::StatefulActionNode {
public:
    RosNavToPose(const std::string& name, const BT::NodeConfiguration& config)
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("x", 1.5, "Target X in map (m)"),
                BT::InputPort<double>("y", 1.0, "Target Y in map (m)"),
                BT::InputPort<double>("yaw", 0.0, "Target yaw (rad)"),
                BT::InputPort<int>("timeout_ms", 60000, "Navigation timeout ms")};
    }

    BT::NodeStatus onStart() override {
        getInput("x", gx_);
        getInput("y", gy_);
        getInput("yaw", gyaw_);
        getInput("timeout_ms", timeout_ms_);
        finished_ = false;
        goal_sent_ = false;
        result_status_ = 0;
        goal_handle_.reset();
        t0_ = std::chrono::steady_clock::now();
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        double dt_ms = std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - t0_).count();
        if (!goal_sent_) {
            if (!g_nav_client || !g_nav_client->wait_for_action_server(std::chrono::milliseconds(50))) {
                if (dt_ms > timeout_ms_) return BT::NodeStatus::FAILURE;
                return BT::NodeStatus::RUNNING;
            }
            auto goal = NavToPose::Goal();
            goal.pose.header.frame_id = "map";
            goal.pose.header.stamp = g_ros_node->now();
            goal.pose.pose.position.x = gx_;
            goal.pose.pose.position.y = gy_;
            goal.pose.pose.orientation.z = std::sin(gyaw_ / 2.0);
            goal.pose.pose.orientation.w = std::cos(gyaw_ / 2.0);
            auto send_opts = rclcpp_action::Client<NavToPose>::SendGoalOptions();
            send_opts.goal_response_callback = [this](std::shared_ptr<rclcpp_action::ClientGoalHandle<NavToPose>> gh) {
                goal_handle_ = gh;
                if (!gh) { finished_ = true; result_status_ = -1; }
            };
            send_opts.result_callback = [this](const rclcpp_action::ClientGoalHandle<NavToPose>::WrappedResult& res) {
                result_status_ = static_cast<int>(res.code);
                finished_ = true;
            };
            t0_ = std::chrono::steady_clock::now();
            (void)g_nav_client->async_send_goal(goal, send_opts);
            goal_sent_ = true;
            RCLCPP_INFO(g_ros_node->get_logger(), "[RosNavToPose] Sent goal (%.2f, %.2f) yaw=%.2f", gx_, gy_, gyaw_);
            return BT::NodeStatus::RUNNING;
        }
        if (finished_) {
            bool ok = (result_status_ == 4);  // action_msgs/msg/GoalStatus::STATUS_SUCCEEDED == 4
            RCLCPP_INFO(g_ros_node->get_logger(), "[RosNavToPose] Goal finished code=%d ok=%d dt=%.2fs", result_status_.load(), ok ? 1 : 0, dt_ms / 1000.0);
            return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        }
        if (dt_ms > timeout_ms_) {
            cancel_goal();
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        cancel_goal();
        RCLCPP_WARN(g_ros_node->get_logger(), "[RosNavToPose] HALTED -> cancelled Nav2 goal via async_cancel_goal!");
    }

private:
    void cancel_goal() {
        if (g_nav_client && goal_handle_) {
            try {
                g_nav_client->async_cancel_goal(goal_handle_);
            } catch (...) {}
        }
    }

    double gx_ = 0, gy_ = 0, gyaw_ = 0, t0_s_ = 0;
    int timeout_ms_ = 60000;
    bool goal_sent_ = false;
    std::atomic<bool> finished_{false};
    std::atomic<int> result_status_{0};
    std::chrono::steady_clock::time_point t0_;
    std::shared_ptr<rclcpp_action::ClientGoalHandle<NavToPose>> goal_handle_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    std::string build_dir = argc > 1 ? argv[1] : "./build";
    std::string xml_path = argc > 2 ? argv[2] : (build_dir + "/../integration/outer_mission_test.xml");
    int scenario = argc > 3 ? std::atoi(argv[3]) : 1;  // 1=normal full mission, 2=mid-nav cancel test

    g_ros_node = std::make_shared<rclcpp::Node>("outer_bt_task_node");
    g_nav_client = rclcpp_action::create_client<NavToPose>(g_ros_node, "/navigate_to_pose");

    // Spin rclcpp in background executor thread so BT ticks run non-blockingly and action callbacks fire promptly
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(g_ros_node);
    std::thread spin_th([&exec]() { exec.spin(); });

    g_odom_sub_keepalive = g_ros_node->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 20, [](std::shared_ptr<const nav_msgs::msg::Odometry> m) {
            std::lock_guard<std::mutex> lk(g_odom_mtx);
            g_odom_vx = m->twist.twist.linear.x;
            g_odom_wz = m->twist.twist.angular.z;
            g_odom_x = m->pose.pose.position.x;
            g_odom_y = m->pose.pose.position.y;
            ++g_odom_cb_count;
        });

    BT::BehaviorTreeFactory factory;
    factory.registerFromPlugin(build_dir + "/libpick_safety_bt.so");
    factory.registerFromPlugin(build_dir + "/libarm_bridge_bt.so");
    factory.registerNodeType<RosNavToPose>("RosNavToPose");

    factory.registerBehaviorTreeFromFile(xml_path);
    auto tree = factory.createTree("OuterMission", BT::Blackboard::create());
    auto bb = tree.rootBlackboard();

    bb->set("cable_present", false);
    bb->set("odom_vel_x", 0.0);
    bb->set("odom_vel_theta", 0.0);
    bb->set("pump_holding", false);
    bb->set("arm_msg", std::string("init"));
    bb->set("lv", false);
    bb->set("pok", false);
    bb->set("mission_ok", false);
    bb->set("pick_start_vx", -999.0);
    bb->set("pick1_max_prior_vx", 0.0);

    // Periodic blackboard updater thread (odom velocity + optional mid-mission cable insert)
    std::atomic<bool> stop_bb{false};
    std::thread bb_th([&]() {
        auto t_start = std::chrono::steady_clock::now();
        bool cable_injected = false;
        while (!stop_bb.load()) {
            double cur_vx = 0.0;
            {
                std::lock_guard<std::mutex> lk(g_odom_mtx);
                cur_vx = g_odom_vx;
                bb->set("odom_vel_x", g_odom_vx);
                bb->set("odom_vel_theta", g_odom_wz);
            }
            {
                static bool pick1_seen = false, place_seen = false;
                static double pick1_vx = -999.0, max_vx_before_pick1 = 0.0;
                std::string am;
                if (bb->get("arm_msg", am)) {}
                if (!pick1_seen) {
                    if (std::abs(cur_vx) > max_vx_before_pick1) max_vx_before_pick1 = std::abs(cur_vx);
                    if (am.rfind("已发送 PICK", 0) == 0 || am.rfind("已发送 PICK_AT_XY", 0) == 0 || am.find("PICK_AT_XY") != std::string::npos) {
                        // only when this is the first pick action (not place)
                        if (am.find("PICK") != std::string::npos) {
                            pick1_seen = true;
                            pick1_vx = cur_vx;
                            bb->set("pick_start_vx", pick1_vx);
                            bb->set("pick1_max_prior_vx", max_vx_before_pick1);
                        }
                    }
                }
            }
            double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
            if (scenario == 2 && el > 5.5 && !cable_injected) {
                bb->set("cable_present", true);
                cable_injected = true;
                std::cout << "TEST_EVENT injected cable_present=true at t=" << el << "s" << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });

    BT::NodeStatus st = BT::NodeStatus::RUNNING;
    auto t0 = std::chrono::steady_clock::now();
    double max_abs_vx_during_still_check = 0.0;
    while (st == BT::NodeStatus::RUNNING) {
        st = tree.tickRoot();
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (el > 110.0) { st = BT::NodeStatus::FAILURE; break; }
    }
    double total_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    stop_bb.store(true);
    if (bb_th.joinable()) bb_th.join();
    tree.haltTree();
    exec.cancel();
    if (spin_th.joinable()) spin_th.join();

    bool lv = false, pok = false, ph = false;
    std::string amsg;
    bb->get("lv", lv); bb->get("pok", pok); bb->get("ph", ph); bb->get("arm_msg", amsg);
    std::lock_guard<std::mutex> lk(g_odom_mtx);
    std::cout << "OUTER_BT_FINAL state=" << (st == BT::NodeStatus::SUCCESS ? "SUCCESS" : (st == BT::NodeStatus::FAILURE ? "FAILURE" : "OTHER"))
              << " total_wall_s=" << total_s << " lv=" << lv << " pok=" << pok << " pump_holding=" << ph
              << " sim_odom_end=(" << g_odom_x << "," << g_odom_y << ") arm_msg=" << amsg << std::endl;
    std::cout.flush(); std::cerr.flush();
    _exit((st == BT::NodeStatus::SUCCESS || scenario == 2) ? 0 : 1);
}
