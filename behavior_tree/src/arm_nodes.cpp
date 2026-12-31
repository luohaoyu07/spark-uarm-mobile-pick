// Arm pick / place BT action plugins (BehaviorTree.CPP v3).
// - sim_mode=true: deterministic simulation with blackboard-driven script & logic clock (sim_clock_ms).
// - sim_mode=false: real non-blocking WebSocket client to arm_web_bridge.py (PICK_AT_XY / PLACE_AT_XY).
#include <behaviortree_cpp_v3/action_node.h>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/condition_node.h>

#include <sys/time.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <vector>

#include "ws_client.hpp"

namespace spark_bt {
// Shared per-process simulation counters (shared across all instances of BridgePickAt / BridgePlaceAt)
static int g_sim_pick_idx = 0;
static int g_sim_place_idx = 0;
static int g_total_pick_calls = 0;
static int g_total_place_calls = 0;
static double g_first_pick_vx = -1.0;


static void append_utf8_cp(std::string& out, unsigned cp) {
    if (cp < 0x80) {
        out.push_back(static_cast<char>(cp));
    } else if (cp < 0x800) {
        out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
        out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
}

static std::string find_val(const std::string& s, const std::string& key) {
    std::string pat = "\"" + key + "\"";
    size_t p = s.find(pat);
    if (p == std::string::npos) return "";
    p = s.find(':', p + pat.size());
    if (p == std::string::npos) return "";
    ++p;
    while (p < s.size() && (s[p] == ' ' || s[p] == '\t')) ++p;
    if (p >= s.size()) return "";
    if (s[p] == '"') {
        ++p;
        std::string out;
        while (p < s.size() && s[p] != '"') {
            if (s[p] == '\\' && p + 1 < s.size()) {
                char esc = s[p + 1];
                if (esc == 'u' && p + 5 < s.size()) {
                    unsigned cp = 0;
                    bool ok_hex = true;
                    for (int k = 0; k < 4; ++k) {
                        char h = s[p + 2 + k];
                        cp <<= 4;
                        if (h >= '0' && h <= '9') cp |= static_cast<unsigned>(h - '0');
                        else if (h >= 'a' && h <= 'f') cp |= static_cast<unsigned>(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F') cp |= static_cast<unsigned>(h - 'A' + 10);
                        else ok_hex = false;
                    }
                    if (ok_hex) {
                        append_utf8_cp(out, cp);
                        p += 6;
                        continue;
                    }
                }
                ++p;
                if (esc == 'n') out.push_back('\n');
                else if (esc == 'r') out.push_back('\r');
                else if (esc == 't') out.push_back('\t');
                else out.push_back(s[p]);
            } else {
                out.push_back(s[p]);
            }
            ++p;
        }
        return out;
    }
    size_t e = p;
    while (e < s.size() && s[e] != ',' && s[e] != '}' && s[e] != ' ' && s[e] != '\n') ++e;
    return s.substr(p, e - p);
}

static std::string extract_object(const std::string& s, const std::string& key) {
    std::string pat = "\"" + key + "\"";
    size_t p = s.find(pat);
    if (p == std::string::npos) return "";
    p = s.find('{', p + pat.size());
    if (p == std::string::npos) return "";
    int depth = 0;
    bool in_str = false;
    for (size_t i = p; i < s.size(); ++i) {
        char c = s[i];
        if (in_str) {
            if (c == '\\') ++i;
            else if (c == '"') in_str = false;
            continue;
        }
        if (c == '"') in_str = true;
        else if (c == '{') ++depth;
        else if (c == '}') {
            --depth;
            if (depth == 0) return s.substr(p, i - p + 1);
        }
    }
    return "";
}

static double wall_now_s() {
    struct timeval tv;
    ::gettimeofday(&tv, nullptr);
    return static_cast<double>(tv.tv_sec) + static_cast<double>(tv.tv_usec) * 1e-6;
}

static std::vector<std::string> split_csv(const std::string& s) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) {
        // trim
        size_t a = item.find_first_not_of(" \t");
        size_t b = item.find_last_not_of(" \t");
        if (a != std::string::npos) out.push_back(item.substr(a, b - a + 1));
    }
    if (out.empty()) out.push_back("ok");
    return out;
}

// Extract top-level {...} objects inside a JSON array under key (e.g. "boxes": [ {...}, {...} ]).
static std::vector<std::string> extract_array_objects(const std::string& s, const std::string& key) {
    std::vector<std::string> out;
    std::string pat = "\"" + key + "\"";
    size_t p = s.find(pat);
    if (p == std::string::npos) return out;
    size_t lb = s.find('[', p + pat.size());
    if (lb == std::string::npos) return out;
    int bdepth = 0, odepth = 0;
    bool in_str = false;
    size_t obj_start = std::string::npos;
    for (size_t i = lb; i < s.size(); ++i) {
        char c = s[i];
        if (in_str) {
            if (c == '\\') ++i;
            else if (c == '"') in_str = false;
            continue;
        }
        if (c == '"') { in_str = true; continue; }
        if (c == '[') { ++bdepth; continue; }
        if (c == ']') {
            if (bdepth == 1 && odepth == 0) break;
            --bdepth;
            continue;
        }
        if (bdepth < 1) continue;
        if (c == '{') {
            if (odepth == 0) obj_start = i;
            ++odepth;
        } else if (c == '}') {
            if (odepth > 0) --odepth;
            if (odepth == 0 && obj_start != std::string::npos) {
                out.push_back(s.substr(obj_start, i - obj_start + 1));
                obj_start = std::string::npos;
            }
        }
    }
    return out;
}

static std::string raw_port_str(const BT::NodeConfiguration& c, const std::string& name) {
    auto it = c.input_ports.find(name);
    return (it == c.input_ports.end()) ? std::string() : it->second;
}

static bool is_remap_raw(const std::string& raw) {
    return raw.size() >= 3 && raw.front() == '{' && raw.back() == '}';
}

static bool str_true(const std::string& v) { return (v == "true" || v == "1"); }

static double num_or(const std::string& s, double defv) {
    try {
        if (s.empty()) return defv;
        return std::stod(s);
    } catch (...) {
        return defv;
    }
}

// Candidate box for dock-time visual re-acquisition (absorbs Nav2 docking position error!)
struct BoxCand {
    double X = 0, Y = 0, u = 0, v = 0, zg = -54.5, area = 0;
    bool reachable = false, complete = false;
};

static std::vector<BoxCand> parse_box_objs(const std::vector<std::string>& objs) {
    std::vector<BoxCand> out;
    for (const auto& o : objs) {
        BoxCand b;
        b.X = num_or(find_val(o, "X"), 0.0);
        b.Y = num_or(find_val(o, "Y"), 0.0);
        b.u = num_or(find_val(o, "u"), 0.0);
        b.v = num_or(find_val(o, "v"), 0.0);
        b.zg = num_or(find_val(o, "z_goal"), -54.5);
        b.area = num_or(find_val(o, "area"), 0.0);
        b.reachable = str_true(find_val(o, "reachable"));
        b.complete = str_true(find_val(o, "complete"));
        out.push_back(b);
    }
    return out;
}

static std::vector<BoxCand> parse_sim_boxes_csv(const std::string& csv) {
    std::vector<BoxCand> out;
    std::stringstream ss(csv);
    std::string rec;
    while (std::getline(ss, rec, ';')) {
        if (rec.empty()) continue;
        std::vector<double> nums;
        std::stringstream rs(rec);
        std::string tok;
        while (std::getline(rs, tok, ',')) nums.push_back(num_or(tok, 0.0));
        if (nums.size() >= 6) {
            BoxCand b;
            b.X = nums[0]; b.Y = nums[1]; b.u = nums[2]; b.v = nums[3];
            b.reachable = (nums[4] > 0.5);
            b.complete = (nums[5] > 0.5);
            b.area = (nums.size() >= 7) ? nums[6] : 8000.0;
            out.push_back(b);
        }
    }
    return out;
}

// Pure selection logic shared by sim & real. Returns true if a box selected (fills best + why).
static bool select_best_box(const std::vector<BoxCand>& cands, bool require_complete, bool use_ref,
                            double ref_x, double ref_y, double max_dist_mm, const std::string& prefer,
                            BoxCand& best, std::string& why) {
    std::vector<int> idx;
    int n_reach = 0, n_complete = 0;
    for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
        if (cands[i].reachable) ++n_reach;
        if (cands[i].complete) ++n_complete;
        if (!cands[i].reachable) continue;
        if (require_complete && !cands[i].complete) continue;
        idx.push_back(i);
    }
    if (idx.empty()) {
        why = "无可达候选盒(总盒数=" + std::to_string(cands.size()) + " 可达数=" + std::to_string(n_reach) + ")";
        return false;
    }
    int chosen = idx[0];
    if (use_ref) {
        double best_d = 1e12;
        bool any_in = false;
        double nearest_any_d = 1e12;
        for (int i : idx) {
            double d = std::hypot(cands[i].X - ref_x, cands[i].Y - ref_y);
            nearest_any_d = std::min(nearest_any_d, d);
            if (d <= max_dist_mm && d < best_d) {
                best_d = d;
                chosen = i;
                any_in = true;
            }
        }
        if (!any_in) {
            why = "最近可达盒距参考点 " + std::to_string(static_cast<int>(std::round(nearest_any_d))) +
                  "mm 超出搜索半径 " + std::to_string(static_cast<int>(max_dist_mm)) + "mm";
            return false;
        }
        best = cands[chosen];
        why = "按参考点最近选中可达盒 dist=" + std::to_string(static_cast<int>(std::round(best_d))) + "mm";
        return true;
    }
    if (prefer == "max_area") {
        for (int i : idx) if (cands[i].area > cands[chosen].area) chosen = i;
        why = "按最大面积选中可达盒";
    } else {
        // Bridge already sorts complete+reachable first, then |S-275|; idx preserves bridge order.
        // Prefer complete among reachable unless filtered:
        if (!require_complete) {
            for (int i : idx) {
                if (cands[i].complete) { chosen = i; break; }
            }
        }
        why = "按桥排序选中首选可达盒";
    }
    best = cands[chosen];
    return true;
}

// Base class shared by Pick and Place to avoid duplicating WebSocket state machine
class BridgeArmActionBase : public BT::StatefulActionNode {
public:
    BridgeArmActionBase(const std::string& name, const BT::NodeConfiguration& config)
        : BT::StatefulActionNode(name, config) {}

    BT::NodeStatus onStart() override {
        phase_ = 0;  // 0=wait task_ack, 1=wait task done
        sim_finished_ = false;
        seen_running_ = false;
        require_verified_ = false;
        ws_.close_fd();
        ack_received_ = false;

        getInput("sim_mode", sim_mode_);
        getInput("timeout_ms", timeout_ms_);
        getInput("bridge_host", host_);
        getInput("bridge_port", port_);
        getInput("use_xy", use_xy_);
        getInput("x", x_);
        getInput("y", y_);
        getInput("u", u_);
        getInput("v", v_);
        getInput("sim_ok_ms", sim_ok_ms_);
        getInput("sim_fail_ms", sim_fail_ms_);
        std::string plan_str = "ok";
        std::string bb_plan;
        const char* plan_key = plan_blackboard_key();
        if (config().blackboard && config().blackboard->get(std::string(plan_key), bb_plan) && !bb_plan.empty()) {
            plan_str = bb_plan;
        }
        // Explicit XML port value takes precedence ONLY if actually written in XML (remap {..} or non-default literal).
        // In BT v3.8.7 input_ports always contains default "ok", which previously overwrote blackboard plan silently!
        std::string raw_sp = raw_port_str(config(), "sim_script");
        if (is_remap_raw(raw_sp) || (raw_sp != "ok" && !raw_sp.empty())) {
            std::string port_plan;
            if (static_cast<bool>(getInput("sim_script", port_plan)) && !port_plan.empty()) plan_str = port_plan;
        }
        auto vec = split_csv(plan_str);
        int use_idx = is_pick() ? g_sim_pick_idx : g_sim_place_idx;
        if (sim_mode_) {
            std::string outcome = vec[std::min(use_idx, static_cast<int>(vec.size()) - 1)];
            cur_ok_ = (outcome == "ok");
            if (is_pick()) ++g_sim_pick_idx; else ++g_sim_place_idx;
        } else {
            cur_ok_ = true;
        }
        if (is_pick()) ++g_total_pick_calls; else ++g_total_place_calls;
        ++try_index_;

        if (sim_mode_) {
            if (is_pick() && g_first_pick_vx < 0.0) {
                double vx_now = 0.0;
                if (config().input_ports.count("odom_vel_x")) getInput("odom_vel_x", vx_now);
                else if (config().blackboard) config().blackboard->get("odom_vel_x", vx_now);
                g_first_pick_vx = std::abs(vx_now);
            }
            sim_start_ms_ = logic_now_ms();
            double dur = cur_ok_ ? sim_ok_ms_ : sim_fail_ms_;
            sim_end_ms_ = sim_start_ms_ + dur;
            out_time_sec_ = dur / 1000.0;
            if (is_pick()) {
                setOutput("pick_sec", out_time_sec_);
            } else {
                setOutput("place_sec", out_time_sec_);
            }
            set_bb_str("arm_action_msg", std::string(is_pick() ? "仿真抓取开始(脚本结果:" : "仿真放置开始(脚本结果:") +
                                           (cur_ok_ ? "ok)" : "fail)"));
            return BT::NodeStatus::RUNNING;
        }

        // Real mode: connect to arm bridge via WebSocket
        getInput("require_verified", require_verified_);
        require_place_verified_ = false;
        getInput("require_place_verified", require_place_verified_);
        wall_cmd_ts_ = wall_now_s();
        mono_start_ms_ = WsClient::now_ms();
        if (!ws_.connect_ws(host_, port_, 2500)) {
            set_ok_flag(false);
            set_bb_str("arm_action_msg", "连不上机械臂桥 WS");
            return BT::NodeStatus::FAILURE;
        }
        ws_.send_text("ARM_ON");
        char cmd[160];
        if (use_xy_) {
            std::snprintf(cmd, sizeof(cmd), is_pick() ? "PICK_AT_XY %.2f %.2f" : "PLACE_AT_XY %.2f %.2f", x_, y_);
        } else {
            std::snprintf(cmd, sizeof(cmd), is_pick() ? "PICK_AT %.2f %.2f" : "PLACE_AT %.2f %.2f", u_, v_);
        }
        wall_cmd_ts_ = wall_now_s();  // capture exact wall clock right before sending command (NO -0.5s window!)
        ws_.send_text(cmd);
        set_bb_str("arm_action_msg", std::string("已发送 ") + cmd);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if (sim_mode_) {
            double now = logic_now_ms();
            // Simulate pump hold during running phase of pick or hold after pick
            if (is_pick()) {
                bool bb_hold = false;
                if (config().blackboard->get("pump_holding", bb_hold)) {}
            }
            if (now < sim_end_ms_) return BT::NodeStatus::RUNNING;
            return finish_sim();
        }

        // Real mode non-blocking pump
        std::string msg;
        int count = 0;
        while (count++ < 25 && ws_.poll_text(msg, 2)) {
            std::string mode = find_val(msg, "mode");
            if (mode == "task_ack") {
                std::string ok_s = find_val(msg, "ok");
                if (phase_ == 0) {
                    if (ok_s == "false" || ok_s == "0") {
                        std::string err = find_val(msg, "error");
                        set_bb_str("arm_action_msg", "指令被拒: " + err);
                        set_ok_flag(false);
                        ws_.close_fd();
                        return BT::NodeStatus::FAILURE;
                    }
                    phase_ = 1;
                    ack_received_ = true;
                    mono_start_ms_ = WsClient::now_ms();
                }
            }
            std::string task_obj = extract_object(msg, "task");
            if (!task_obj.empty()) {
                double ts = 0.0;
                try { ts = std::stod(find_val(task_obj, "ts")); } catch (...) {}
                bool active = (find_val(task_obj, "active") == "true");
                std::string state = find_val(task_obj, "state");
                bool lv = str_true(find_val(task_obj, "lift_verified"));
                last_task_ts_ = ts;
                last_state_ = state;
                // Mark that we have seen OUR running task (active=true generated after command sent).
                if (active && ts >= wall_cmd_ts_ - 0.05) {
                    seen_running_ = true;
                }
                // Terminal acceptance: immune to stale queued telemetry from previous task!
                // Either we already observed running state, or task ts strictly post-dates our command send time.
                bool fresh_ts = (ts > wall_cmd_ts_) || (seen_running_ && ts >= wall_cmd_ts_ - 0.05);
                if (phase_ == 1 && !active && fresh_ts && state != "running" && state != "placing") {
                    double dt = (WsClient::now_ms() - mono_start_ms_) / 1000.0;
                    std::string msg_txt = find_val(task_obj, "msg");
                    if (is_pick()) setOutput("pick_sec", dt);
                    else setOutput("place_sec", dt);
                    if (state == "holding_unverified" || state == "holding") {
                        // lift_verified output must reflect bridge's real verification flag (not hardcoded true!)
                        if (is_pick()) {
                            setOutput("lift_verified", lv);
                        } else {
                            setOutput("place_ok", true);
                        }
                        set_bb("pump_holding", true);
                        set_bb_str("arm_action_msg", "已吸起并保持吸附(lv=" + std::string(lv ? "1" : "0") + "): " + msg_txt);
                        ws_.close_fd();
                        if (is_pick() && require_verified_ && !lv) {
                            set_bb_str("arm_action_msg", "已吸起但自检未核验(require_verified=true): " + msg_txt);
                            return BT::NodeStatus::FAILURE;
                        }
                        return BT::NodeStatus::SUCCESS;
                    }
                    if (state == "done") {
                        // v1239 bridge returns place_verified: true/false/null. Only explicit false means bridge detected transit drop.
                        std::string pv_raw = find_val(task_obj, "place_verified");
                        bool pv_explicit_false = (pv_raw == "false");
                        set_ok_flag(!(require_place_verified_ && pv_explicit_false));
                        if (!is_pick()) setOutput("place_verified", !pv_explicit_false);
                        set_bb("pump_holding", false);
                        if (require_place_verified_ && pv_explicit_false) {
                            set_bb_str("arm_action_msg", "放置深度复检未确认到位(require_place_verified=true，可能途中掉盒): " + msg_txt);
                            ws_.close_fd();
                            return BT::NodeStatus::FAILURE;
                        }
                        set_bb_str("arm_action_msg", "轻放完成: " + msg_txt);
                        ws_.close_fd();
                        return BT::NodeStatus::SUCCESS;
                    }
                    if (state == "error" || state == "aborted" || state == "idle") {
                        set_ok_flag(false);
                        set_bb_str("arm_action_msg", "动作终止: " + msg_txt);
                        // Bridge guarantees pump OFF on idle & pick giveup/error; on aborted msg tells whether vented.
                        if (state == "idle") {
                            set_bb("pump_holding", false);
                        } else if (state == "error") {
                            if (is_pick() || msg_txt.find("已松泵") != std::string::npos) set_bb("pump_holding", false);
                        } else if (state == "aborted") {
                            if (msg_txt.find("已松泵") != std::string::npos) set_bb("pump_holding", false);
                        }
                        ws_.close_fd();
                        return BT::NodeStatus::FAILURE;
                    }
                }
            }
        }
        // heartbeat PING every 0.5s for bridge watchdog
        uint64_t now = WsClient::now_ms();
        if (now - last_ping_ms_ > 500) {
            last_ping_ms_ = now;
            ws_.send_text("PING");
        }
        if (now - mono_start_ms_ > static_cast<uint64_t>(timeout_ms_)) {
            ws_.send_text("TASK_ABORT");
            ws_.close_fd();
            set_bb_str("arm_action_msg", "桥动作超时已发 TASK_ABORT");
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        if (!sim_mode_ && ws_.connected()) {
            // Abort ongoing motion; bridge keeps pump state to prevent dropping box
            ws_.send_text("TASK_ABORT");
            ws_.close_fd();
        }
        set_bb_str("arm_action_msg", std::string(is_pick() ? "抓取被高优先级分支打断(保持原泵态)" : "放置被打断(保持原泵态)"));
    }

protected:
    virtual bool is_pick() const = 0;
    virtual const char* plan_blackboard_key() const = 0;
    virtual const char* sec_port_name() const = 0;

    double logic_now_ms() const {
        double sim_t = -1.0;
        getInput("sim_clock_ms", sim_t);
        if (sim_t >= 0.0) return sim_t;
        return std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void set_bb_str(const std::string& k, const std::string& v) {
        if (k == "arm_action_msg") {
            setOutput("arm_msg", v);
            if (config().blackboard) { try { config().blackboard->set("arm_action_msg", v); } catch (...) {} }
        } else if (config().blackboard) {
            try { config().blackboard->set(k, v); } catch (...) {}
        }
    }
    void set_ok_flag(bool v) {
        if (is_pick()) setOutput("lift_verified", v);
        else setOutput("place_ok", v);
    }
    void set_bb(const std::string& k, bool v) {
        if (k == "pump_holding") {
            setOutput("pump_holding", v);
            if (config().blackboard) { try { config().blackboard->set("pump_holding", v); } catch (...) {} }
        } else if (config().blackboard) {
            try { config().blackboard->set(k, v); } catch (...) {}
        }
    }

    virtual BT::NodeStatus finish_sim() {
        if (is_pick()) {
            if (cur_ok_) {
                set_ok_flag(true);
                setOutput("pick_sec", out_time_sec_);
                set_bb("pump_holding", true);
                set_bb_str("arm_action_msg", "仿真已吸起并核验离地(lift_verified=true)");
                return BT::NodeStatus::SUCCESS;
            } else {
                set_ok_flag(false);
                setOutput("pick_sec", out_time_sec_);
                set_bb("pump_holding", false);
                set_bb_str("arm_action_msg", "仿真吸空未离地(自检未通过)");
                return BT::NodeStatus::FAILURE;
            }
        } else {
            if (cur_ok_) {
                setOutput("place_sec", out_time_sec_);
                set_bb("pump_holding", false);
                set_bb_str("arm_action_msg", "仿真轻放完成(已关泵)");
                return BT::NodeStatus::SUCCESS;
            } else {
                set_bb_str("arm_action_msg", "仿真放置异常");
                return BT::NodeStatus::FAILURE;
            }
        }
    }

    spark_bt::WsClient ws_;
    bool sim_mode_ = true, use_xy_ = true, cur_ok_ = true;
    int timeout_ms_ = 40000, port_ = 9092, phase_ = 0, try_index_ = 0;
    bool seen_running_ = false, require_verified_ = false, require_place_verified_ = false;
    int sim_ok_ms_ = 9000, sim_fail_ms_ = 8500;
    double x_ = 0, y_ = 0, u_ = 0, v_ = 0, sim_start_ms_ = 0, sim_end_ms_ = 0, out_time_sec_ = 0;
    double wall_cmd_ts_ = 0, last_task_ts_ = 0;
    uint64_t mono_start_ms_ = 0, last_ping_ms_ = 0;
    std::string host_ = "127.0.0.1", last_state_;
    bool ack_received_ = false, sim_finished_ = false;
};

class BridgePickAt : public BridgeArmActionBase {
public:
    BridgePickAt(const std::string& name, const BT::NodeConfiguration& config)
        : BridgeArmActionBase(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("x", 0.0, "Target X (P2220 mm)"),
                BT::InputPort<double>("y", 0.0, "Target Y (P2220 mm)"),
                BT::InputPort<bool>("use_xy", true, "Use physical XY"),
                BT::InputPort<bool>("require_verified", false, "If true, pick fails when bridge lift_verified is false"),
                BT::InputPort<double>("u", 300.0, "Pixel u"),
                BT::InputPort<double>("v", 380.0, "Pixel v"),
                BT::InputPort<int>("timeout_ms", 40000, "Timeout ms"),
                BT::InputPort<bool>("sim_mode", true, "Simulation mode"),
                BT::InputPort<std::string>("sim_script", "ok", "CSV outcomes e.g. fail,ok"),
                BT::InputPort<int>("sim_ok_ms", 9000, "Simulated success duration ms"),
                BT::InputPort<int>("sim_fail_ms", 8500, "Simulated failure duration ms"),
                BT::InputPort<std::string>("bridge_host", "127.0.0.1", "Bridge host"),
                BT::InputPort<int>("bridge_port", 9092, "Bridge port"),
                BT::OutputPort<bool>("lift_verified", "Lift verified flag"),
                BT::InputPort<double>("odom_vel_x", 0.0, "Chassis vx at pick start"),
                BT::OutputPort<double>("pick_sec", "Pick duration seconds"),
                BT::InputPort<double>("sim_clock_ms", -1.0, "Simulation logic clock ms"),
                BT::OutputPort<bool>("pump_holding", "Pump hold state"),
                BT::OutputPort<std::string>("arm_msg", "Arm action message"),
                BT::OutputPort<std::string>("pick_msg", "Status message")};
    }

protected:
    bool is_pick() const override { return true; }
    const char* plan_blackboard_key() const override { return "pick_sim_plan"; }
    const char* sec_port_name() const override { return "pick_sec"; }
};

class BridgePlaceAt : public BridgeArmActionBase {
public:
    BridgePlaceAt(const std::string& name, const BT::NodeConfiguration& config)
        : BridgeArmActionBase(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("x", 0.0, "Place X (P2220 mm)"),
                BT::InputPort<double>("y", 0.0, "Place Y (P2220 mm)"),
                BT::InputPort<bool>("use_xy", true, "Use physical XY"),
                BT::InputPort<bool>("require_verified", false, "If true, pick fails when bridge lift_verified is false"),
                BT::InputPort<bool>("require_place_verified", false, "If true, place fails when bridge explicitly reports place_verified=false (transit drop detected)"),
                BT::InputPort<double>("u", 300.0, "Pixel u"),
                BT::InputPort<double>("v", 400.0, "Pixel v"),
                BT::InputPort<int>("timeout_ms", 40000, "Timeout ms"),
                BT::InputPort<bool>("sim_mode", true, "Simulation mode"),
                BT::InputPort<std::string>("sim_script", "ok", "CSV outcomes"),
                BT::InputPort<int>("sim_ok_ms", 9500, "Simulated success ms"),
                BT::InputPort<int>("sim_fail_ms", 9000, "Simulated failure ms"),
                BT::InputPort<std::string>("bridge_host", "127.0.0.1", "Bridge host"),
                BT::InputPort<int>("bridge_port", 9092, "Bridge port"),
                BT::OutputPort<bool>("place_ok", "Place ok flag"),
                BT::OutputPort<bool>("place_verified", "False when bridge explicitly reports place_verified=false (transit drop); true otherwise (including null/missing)"),
                BT::OutputPort<double>("place_sec", "Place duration seconds"),
                BT::InputPort<double>("sim_clock_ms", -1.0, "Simulation logic clock ms"),
                BT::OutputPort<bool>("pump_holding", "Pump hold state"),
                BT::OutputPort<std::string>("arm_msg", "Arm action message")};
    }

    BT::NodeStatus onStart() override {
        auto st = BridgeArmActionBase::onStart();
        return st;
    }

protected:
    bool is_pick() const override { return false; }
    const char* plan_blackboard_key() const override { return "place_sim_plan"; }
    const char* sec_port_name() const override { return "place_sec"; }

    BT::NodeStatus finish_sim() override {
        auto st = BridgeArmActionBase::finish_sim();
        bool ok = (st == BT::NodeStatus::SUCCESS);
        setOutput("place_ok", ok);
        return st;
    }
};

// Dock-time visual re-acquisition node (AcquireBridgeTarget):
// Queries bridge DEPTH_BOXES after chassis settles, picks a reachable box (nearest to ref within max_dist_mm or best ranked),
// and outputs target_u/v (for BridgePickAt use_xy=false -> PICK_AT with v1238 depth surface adaptation!) and target_x/y.
class AcquireBridgeTarget : public BT::StatefulActionNode {
public:
    AcquireBridgeTarget(const std::string& name, const BT::NodeConfiguration& config)
        : BT::StatefulActionNode(name, config) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>("bridge_host", "127.0.0.1", "Bridge host"),
                BT::InputPort<int>("bridge_port", 9092, "Bridge port"),
                BT::InputPort<int>("timeout_ms", 4000, "Timeout ms"),
                BT::InputPort<bool>("use_ref", false, "Filter boxes by distance to ref_x/ref_y"),
                BT::InputPort<double>("ref_x", 0.0, "Reference P2220 X mm"),
                BT::InputPort<double>("ref_y", 0.0, "Reference P2220 Y mm"),
                BT::InputPort<double>("max_dist_mm", 160.0, "Max allowed distance from ref point mm"),
                BT::InputPort<bool>("require_complete", false, "Only accept complete (unoccluded) box tops"),
                BT::InputPort<std::string>("prefer", "ranked", "ranked or max_area (used when use_ref=false)"),
                BT::InputPort<double>("max_frame_age_s", 2.5, "Reject depth frames older than this seconds"),
                BT::InputPort<bool>("sim_mode", true, "Simulation mode"),
                BT::InputPort<std::string>("sim_boxes_csv", "256,122,255,397,1,1", "Sim boxes: X,Y,u,v,reach,complete;..."),
                BT::InputPort<int>("sim_delay_ms", 120, "Simulated acquisition delay ms"),
                BT::InputPort<bool>("sim_fail", false, "Force simulated acquisition failure"),
                BT::InputPort<double>("sim_clock_ms", -1.0, "Simulation logic clock ms"),
                BT::OutputPort<bool>("found", "Whether a valid reachable box was found"),
                BT::OutputPort<double>("target_x", "Selected P2220 X"),
                BT::OutputPort<double>("target_y", "Selected P2220 Y"),
                BT::OutputPort<double>("target_u", "Selected pixel u"),
                BT::OutputPort<double>("target_v", "Selected pixel v"),
                BT::OutputPort<double>("z_goal", "Suggested press Z goal"),
                BT::OutputPort<double>("acq_sec", "Acquisition duration seconds"),
                BT::OutputPort<std::string>("acq_msg", "Acquisition detail message")};
    }

    BT::NodeStatus onStart() override {
        getInput("bridge_host", host_);
        getInput("bridge_port", port_);
        getInput("timeout_ms", timeout_ms_);
        getInput("use_ref", use_ref_);
        getInput("ref_x", ref_x_);
        getInput("ref_y", ref_y_);
        getInput("max_dist_mm", max_dist_mm_);
        getInput("require_complete", require_complete_);
        getInput("prefer", prefer_);
        getInput("max_frame_age_s", max_frame_age_s_);
        getInput("sim_mode", sim_mode_);
        std::string csv = "256,122,255,397,1,1";
        getInput("sim_boxes_csv", csv);
        getInput("sim_delay_ms", sim_delay_ms_);
        getInput("sim_fail", sim_fail_);
        ws_.close_fd();
        sim_start_ms_ = logic_now_ms();
        setOutput("found", false);

        if (sim_mode_) {
            sim_cands_ = parse_sim_boxes_csv(csv);
            sim_end_ms_ = sim_start_ms_ + sim_delay_ms_;
            if (sim_delay_ms_ <= 0) return finish_sim();
            return BT::NodeStatus::RUNNING;
        }

        mono_start_ms_ = WsClient::now_ms();
        if (!ws_.connect_ws(host_, port_, 1500)) {
            setOutput("found", false);
            setOutput("acq_sec", 0.0);
            setOutput("acq_msg", "AcquireBridgeTarget 连不上机械臂桥 WS");
            return BT::NodeStatus::FAILURE;
        }
        ws_.send_text("DEPTH_BOXES");
        setOutput("acq_msg", "已发送 DEPTH_BOXES 查询到站视野内物块");
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        if (sim_mode_) {
            if (logic_now_ms() < sim_end_ms_) return BT::NodeStatus::RUNNING;
            return finish_sim();
        }
        std::string msg;
        int count = 0;
        while (count++ < 25 && ws_.poll_text(msg, 2)) {
            if (find_val(msg, "mode") != "depth_boxes") continue;
            double dt = (WsClient::now_ms() - mono_start_ms_) / 1000.0;
            setOutput("acq_sec", dt);
            if (find_val(msg, "ok") == "false" || find_val(msg, "ok") == "0") {
                ws_.close_fd();
                setOutput("found", false);
                setOutput("acq_msg", "DEPTH_BOXES 失败: " + find_val(msg, "error"));
                return BT::NodeStatus::FAILURE;
            }
            double fts = num_or(find_val(msg, "frame_ts"), wall_now_s());
            double age = wall_now_s() - fts;
            if (age > max_frame_age_s_) {
                ws_.close_fd();
                setOutput("found", false);
                setOutput("acq_msg", "深度帧过旧 age=" + std::to_string(age).substr(0, 4) + "s");
                return BT::NodeStatus::FAILURE;
            }
            auto cands = parse_box_objs(extract_array_objects(msg, "boxes"));
            BoxCand best;
            std::string why;
            bool ok = select_best_box(cands, require_complete_, use_ref_, ref_x_, ref_y_, max_dist_mm_, prefer_, best, why);
            ws_.close_fd();
            setOutput("found", ok);
            if (ok) {
                setOutput("target_x", best.X);
                setOutput("target_y", best.Y);
                setOutput("target_u", best.u);
                setOutput("target_v", best.v);
                setOutput("z_goal", best.zg);
            }
            setOutput("acq_msg", (ok ? "到站视觉重定位成功: " : "到站视觉重定位失败: ") + why +
                                   " (目标X=" + std::to_string(best.X).substr(0, 6) + ")");
            return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        }
        uint64_t now = WsClient::now_ms();
        if (now - mono_start_ms_ > static_cast<uint64_t>(timeout_ms_)) {
            ws_.close_fd();
            setOutput("found", false);
            setOutput("acq_sec", timeout_ms_ / 1000.0);
            setOutput("acq_msg", "AcquireBridgeTarget 超时未收到 DEPTH_BOXES");
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override { ws_.close_fd(); }

private:
    double logic_now_ms() const {
        double sim_t = -1.0;
        getInput("sim_clock_ms", sim_t);
        if (sim_t >= 0.0) return sim_t;
        return std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    BT::NodeStatus finish_sim() {
        double dt = (logic_now_ms() - sim_start_ms_) / 1000.0;
        setOutput("acq_sec", dt);
        if (sim_fail_) {
            setOutput("found", false);
            setOutput("acq_msg", "仿真注入视觉重定位失败");
            return BT::NodeStatus::FAILURE;
        }
        BoxCand best;
        std::string why;
        bool ok = select_best_box(sim_cands_, require_complete_, use_ref_, ref_x_, ref_y_, max_dist_mm_, prefer_, best, why);
        setOutput("found", ok);
        if (ok) {
            setOutput("target_x", best.X);
            setOutput("target_y", best.Y);
            setOutput("target_u", best.u);
            setOutput("target_v", best.v);
            setOutput("z_goal", best.zg);
        }
        setOutput("acq_msg", std::string(ok ? "仿真重定位成功: " : "仿真重定位失败: ") + why);
        return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    spark_bt::WsClient ws_;
    std::string host_ = "127.0.0.1", prefer_ = "ranked";
    int port_ = 9092, timeout_ms_ = 4000, sim_delay_ms_ = 120;
    bool use_ref_ = false, require_complete_ = false, sim_mode_ = true, sim_fail_ = false;
    double ref_x_ = 0, ref_y_ = 0, max_dist_mm_ = 160.0, max_frame_age_s_ = 2.5;
    double sim_start_ms_ = 0, sim_end_ms_ = 0;
    uint64_t mono_start_ms_ = 0;
    std::vector<BoxCand> sim_cands_;
};

// CarryWatch condition node: monitors bridge CARRY_CHECK during chassis transit (used inside Parallel monitor branch).
// Returns FAILURE immediately when bridge confirms held box lost; stateless wrt bt_navigator tick rate via interval_ms throttle.
// Ignores busy (arm task running) replies so it never false-aborts during active pick/place tasks.
class BridgeCarryWatch : public BT::ConditionNode {
public:
    BridgeCarryWatch(const std::string& name, const BT::NodeConfiguration& config)
        : BT::ConditionNode(name, config) {}

    ~BridgeCarryWatch() override { ws_.close_fd(); }

    static BT::PortsList providedPorts() {
        return {BT::InputPort<bool>("enabled", true, "Enable carry monitoring"),
                BT::InputPort<std::string>("bridge_host", "127.0.0.1", "Bridge host"),
                BT::InputPort<int>("bridge_port", 9092, "Bridge port"),
                BT::InputPort<int>("interval_ms", 1000, "Min period between CARRY_CHECK queries"),
                BT::InputPort<int>("stale_timeout_ms", 3500, "Max wait for CARRY_CHECK reply before timeout handling"),
                BT::InputPort<bool>("fail_on_timeout", false, "If true, comm timeout returns FAILURE (fail-closed); else keep last known state"),
                BT::OutputPort<std::string>("carry_msg", "Last carry status message")};
    }

    BT::NodeStatus tick() override {
        bool enabled = true;
        getInput("enabled", enabled);
        if (!enabled) return BT::NodeStatus::SUCCESS;
        std::string host = "127.0.0.1";
        getInput("bridge_host", host);
        getInput("bridge_port", port_);
        getInput("interval_ms", interval_ms_);
        getInput("stale_timeout_ms", stale_ms_);
        getInput("fail_on_timeout", fail_to_);

        uint64_t now = WsClient::now_ms();
        if (last_init_host_ != host || last_init_port_ != port_) {
            ws_.close_fd();
            last_query_ms_ = 0;
            query_sent_ms_ = 0;
            has_reply_ = false;
            last_carry_ok_ = true;
            last_init_host_ = host;
            last_init_port_ = port_;
        }

        // Non-blocking drain of replies
        std::string msg;
        int cnt = 0;
        while (cnt++ < 10 && ws_.poll_text(msg, 0)) {
            if (find_val(msg, "mode") != "carry_check") continue;
            // Ignore busy responses during active arm tasks
            std::string ok_s = find_val(msg, "ok");
            if (ok_s == "false" || ok_s == "0") continue;
            std::string co = find_val(msg, "carry_ok");
            bool ok_carry = co.empty() ? str_true(find_val(msg, "holding")) : str_true(co);
            last_carry_ok_ = ok_carry;
            has_reply_ = true;
            query_sent_ms_ = 0;
            setOutput("carry_msg", std::string("携物检查: ") + (last_carry_ok_ ? "携物状态正常/未进入携物" : "检测到意外掉盒!") + " (" + find_val(msg, "reason") + ")");
            if (!last_carry_ok_) return BT::NodeStatus::FAILURE;
        }

        if (!ws_.connected()) {
            if (!ws_.connect_ws(host, port_, 600)) {
                if (query_sent_ms_ == 0) query_sent_ms_ = now;
                return timeout_verdict(now, "连不上桥WS(携物监控)");
            }
            last_query_ms_ = 0;  // send query right away on new connection
        }

        if (query_sent_ms_ != 0 && (now - query_sent_ms_) > static_cast<uint64_t>(std::max(200, stale_ms_))) {
            return timeout_verdict(now, "CARRY_CHECK 应答超时");
        }

        if (now - last_query_ms_ >= static_cast<uint64_t>(std::max(100, interval_ms_))) {
            ws_.send_text("CARRY_CHECK");
            last_query_ms_ = now;
            query_sent_ms_ = now;
        }
        return (has_reply_ && !last_carry_ok_) ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    }

private:
    BT::NodeStatus timeout_verdict(uint64_t now, const std::string& why) {
        setOutput("carry_msg", why);
        if (fail_to_) {
            setOutput("carry_msg", why + " -> fail-closed 触发急停");
            return BT::NodeStatus::FAILURE;
        }
        // Re-arm query timer so we retry next interval without spamming
        query_sent_ms_ = 0;
        last_query_ms_ = now;
        return BT::NodeStatus::SUCCESS;
    }

    spark_bt::WsClient ws_;
    std::string last_init_host_;
    int last_init_port_ = 0, port_ = 9092, interval_ms_ = 1000, stale_ms_ = 3500;
    bool fail_to_ = false, has_reply_ = false, last_carry_ok_ = true;
    uint64_t last_query_ms_ = 0, query_sent_ms_ = 0;
};

}  // namespace spark_bt

extern "C" __attribute__((visibility("default"))) double bt_get_first_pick_vx() { return spark_bt::g_first_pick_vx; }
extern "C" __attribute__((visibility("default"))) void bt_reset_sim_counters() {
    spark_bt::g_sim_pick_idx = 0;
    spark_bt::g_sim_place_idx = 0;
    spark_bt::g_total_pick_calls = 0;
    spark_bt::g_total_place_calls = 0;
    spark_bt::g_first_pick_vx = -1.0;
}
extern "C" __attribute__((visibility("default"))) int bt_get_sim_stat(const char* name) {
    std::string k(name ? name : "");
    if (k == "pick_calls") return spark_bt::g_total_pick_calls;
    if (k == "place_calls") return spark_bt::g_total_place_calls;
    if (k == "pick_script_idx") return spark_bt::g_sim_pick_idx;
    return 0;
}

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<spark_bt::BridgePickAt>("BridgePickAt");
    factory.registerNodeType<spark_bt::BridgePlaceAt>("BridgePlaceAt");
    factory.registerNodeType<spark_bt::AcquireBridgeTarget>("AcquireBridgeTarget");
    factory.registerNodeType<spark_bt::BridgeCarryWatch>("BridgeCarryWatch");
}
