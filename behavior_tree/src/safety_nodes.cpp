// Safety & Settle BT nodes plugin for bt_navigator / standalone BT runner.
// Compile with -DBT_PLUGIN_EXPORT to export BT_RegisterNodesFromPlugin.
#include <behaviortree_cpp_v3/action_node.h>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/condition_node.h>

#include <chrono>
#include <fstream>
#include <string>

namespace spark_bt {

// BehaviorTree.CPP v3.8.7: config().input_ports ALWAYS contains ALL declared ports populated with defaults!
// So config().input_ports.count(name) is ALWAYS 1, and getInput() on an unmapped port returns the default value!
// To know if user explicitly remapped a port to blackboard in XML, inspect raw string (e.g. "{my_key}").
static std::string raw_port(const BT::NodeConfiguration& c, const std::string& name) {
    auto it = c.input_ports.find(name);
    return (it == c.input_ports.end()) ? std::string() : it->second;
}

static bool is_remap_str(const std::string& raw) {
    return raw.size() >= 3 && raw.front() == '{' && raw.back() == '}';
}

// Condition node: blocks chassis motion branches when an Ethernet cable is present.
// Fail-safe policy: if cable state cannot be determined in sysfs mode, assume cable IS present (FAILURE).
class CableSafetyGate : public BT::ConditionNode {
public:
    CableSafetyGate(const std::string& name, const BT::NodeConfiguration& config)
        : BT::ConditionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>("mode", "blackboard", "sysfs or blackboard"),
                BT::InputPort<std::string>("iface", "enp114s0", "Network interface for sysfs mode"),
                BT::InputPort<std::string>("key", "cable_present", "Blackboard boolean key for cable presence"),
                BT::InputPort<bool>("cable_present", false, "Explicit port override (for subtree remap)"),
                BT::InputPort<bool>("allow_when_cable", false, "Set true to allow motion even with cable")};
    }

    BT::NodeStatus tick() override {
        std::string mode = "blackboard", iface = "enp114s0", key = "cable_present";
        bool allow = false;
        getInput("mode", mode);
        getInput("iface", iface);
        getInput("key", key);
        getInput("allow_when_cable", allow);

        bool cable_present = false;
        if (mode == "sysfs") {
            std::ifstream f("/sys/class/net/" + iface + "/carrier");
            std::string s;
            if (!f.is_open() || !(f >> s)) {
                return allow ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
            }
            cable_present = (s == "1");
        } else {
            // Prefer explicit XML remap (e.g. cable_present="{my_flag}") if present; otherwise read blackboard key `key`.
            std::string raw_cp = raw_port(config(), "cable_present");
            bool got_val = false;
            // Note BT v3.8 stringifies bool false default as "0", NOT "false"!
            if (is_remap_str(raw_cp)) {
                got_val = static_cast<bool>(getInput("cable_present", cable_present));
            } else if (raw_cp == "1" || raw_cp == "true") {
                cable_present = true;
                got_val = true;
            } else if (raw_cp == "false") {
                // Explicit literal "false" in XML (default bool port stringifies to "0", never "false")
                cable_present = false;
                got_val = true;
            } else if (config().blackboard) {
                got_val = config().blackboard->get(key, cable_present);
            }
            if (!got_val) {
                // FAIL-SAFE: cannot determine cable state from blackboard -> assume cable IS present -> block motion!
                return allow ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
            }
        }
        return (cable_present && !allow) ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    }
};

// Action node: returns SUCCESS only after linear & angular velocity stay below thresholds for dwell_ms.
// Reads odom velocity from blackboard keys (updated by odometry monitor or simulation model).
// Uses simulation logic clock if blackboard key "sim_clock_ms" exists (double), else steady_clock.
class WaitRobotSettled : public BT::StatefulActionNode {
public:
    WaitRobotSettled(const std::string& name, const BT::NodeConfiguration& config)
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("max_lin_vel", 0.03, "Max linear speed m/s to consider settled"),
                BT::InputPort<double>("max_ang_vel", 0.06, "Max angular speed rad/s"),
                BT::InputPort<int>("dwell_ms", 400, "Continuous settled duration required (ms)"),
                BT::InputPort<int>("timeout_ms", 6000, "Max wait time before failing (ms)"),
                BT::InputPort<std::string>("lin_key", "odom_vel_x", "Blackboard key for vx"),
                BT::InputPort<std::string>("ang_key", "odom_vel_theta", "Blackboard key for wz"),
                BT::InputPort<double>("odom_vel_x", 0.0, "Port input vx (subtree remap)"),
                BT::InputPort<double>("odom_vel_theta", 0.0, "Port input wz (subtree remap)"),
                BT::InputPort<double>("sim_clock_ms", -1.0, "Simulation logic clock ms"),
                BT::InputPort<bool>("require_vel_source", true, "Fail-safe: fail instead of pretending vx=0 if no velocity source exists"),
                BT::OutputPort<double>("out_wait_ms", "Actual settle wait time (ms)")};
    }

    BT::NodeStatus onStart() override {
        use_port_vel_ = (config().input_ports.count("odom_vel_x") > 0);
        settled_start_ = clock_now_ms();
        wall_start_ = clock_now_ms();
        dwell_accum_ok_ = false;
        double ms = 0;
        getInput("max_lin_vel", max_lin_v_);
        getInput("max_ang_vel", max_ang_v_);
        getInput("dwell_ms", dwell_ms_);
        getInput("timeout_ms", timeout_ms_);
        getInput("lin_key", lin_key_);
        getInput("ang_key", ang_key_);
        getInput("require_vel_source", require_vel_source_);
        // Resolve velocity source: explicit XML port remap/literal first, else blackboard key; NEVER silently use default 0!
        std::string raw_vx = raw_port(config(), "odom_vel_x");
        has_port_vel_ = is_remap_str(raw_vx) || (raw_vx != "0.000000" && raw_vx != "0" && !raw_vx.empty());
        has_bb_vel_ = false;
        if (!has_port_vel_ && config().blackboard) {
            double tmp_v = 0.0;
            has_bb_vel_ = config().blackboard->get(lin_key_, tmp_v);
        }
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        double vx = 0.0, wz = 0.0;
        if (has_port_vel_) {
            getInput("odom_vel_x", vx);
            getInput("odom_vel_theta", wz);
        } else if (has_bb_vel_ && config().blackboard) {
            if (!config().blackboard->get(lin_key_, vx)) vx = 0.0;
            if (!config().blackboard->get(ang_key_, wz)) wz = 0.0;
        } else if (require_vel_source_) {
            // Fail closed: no real velocity data source -> never treat robot as stationary!
            setOutput("out_wait_ms", -1.0);
            return BT::NodeStatus::FAILURE;
        }
        bool ok = (std::abs(vx) <= max_lin_v_ && std::abs(wz) <= max_ang_v_);
        double now = clock_now_ms();
        double total_ms = now - wall_start_;
        if (ok) {
            if (!dwell_accum_ok_) {
                dwell_accum_ok_ = true;
                dwell_start_ = now;
            }
            double held = now - dwell_start_;
            // Count start instant toward dwell so initial already-still robot passes on first tick if dwell<=tick_dt
            if (held >= static_cast<double>(dwell_ms_)) {
                setOutput("out_wait_ms", total_ms);
                return BT::NodeStatus::SUCCESS;
            }
        } else {
            dwell_accum_ok_ = false;
        }
        if (total_ms > static_cast<double>(timeout_ms_)) {
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {}

private:
    bool use_port_vel_ = false;
    double clock_now_ms() const {
        double sim_t = -1.0;
        getInput("sim_clock_ms", sim_t);
        if (sim_t >= 0.0) return sim_t;
        return std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

public:
    // allow toggling sim clock detection at runtime (default: auto-detect via sim_clock_ms presence)
    double max_lin_v_ = 0.03, max_ang_v_ = 0.06;
    int dwell_ms_ = 400, timeout_ms_ = 6000;
    std::string lin_key_ = "odom_vel_x", ang_key_ = "odom_vel_theta";
    double settled_start_ = 0, wall_start_ = 0, dwell_start_ = 0;
    bool dwell_accum_ok_ = false;
    bool use_sim_clock_ = true;
    bool has_port_vel_ = false, has_bb_vel_ = false, require_vel_source_ = true;
};

}  // namespace spark_bt

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<spark_bt::CableSafetyGate>("CableSafetyGate");
    factory.registerNodeType<spark_bt::WaitRobotSettled>("WaitRobotSettled");
}
