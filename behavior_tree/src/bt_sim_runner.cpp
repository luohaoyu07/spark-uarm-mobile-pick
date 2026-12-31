// Standalone BehaviorTree simulation, scenario test & live monitor runner.
// - Loads REAL compiled plugin .so files via factory.registerFromPlugin (same API as Nav2 bt_navigator).
// - Registers local Mock NavigateToPose (NEVER connects to real robot motion; updates simulated velocity only).
// - Publishes live tree & blackboard state over built-in HTTP server (default port 19095) for Web dashboard.
// - Also starts BT::PublisherZMQ (ports 16661 / 16662) compatible with Groot debugger.
#include <behaviortree_cpp_v3/action_node.h>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/control_node.h>
#include <behaviortree_cpp_v3/decorator_node.h>
#include <behaviortree_cpp_v3/loggers/bt_zmq_publisher.h>

#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

static std::atomic<double> g_sim_clock_ms{0.0};
static std::atomic<double> g_sim_vx{0.0};
static std::atomic<double> g_sim_wz{0.0};
static std::atomic<bool> g_nav_running{false};
static double g_tau_ms = 320.0;         // chassis inertia time constant (ms)
static int g_nav_starts = 0;            // total NavigateToPose starts (must stay 0 when cable inserted!)
static int g_nav_cancels = 0;           // NavigateToPose halted (cancelled) count
static int g_pick_tick_starts = 0;
static double g_first_pick_vx = -1.0;   // |vx| observed at moment pick starts (must be <=0.03!)
static bool g_nav_block_once = false;   // inject one-time navigation failure
static int g_nav_blocks = 0;
static std::mutex g_events_mtx;
static std::vector<std::string> g_events;

static void push_event(const std::string& s) {
    std::lock_guard<std::mutex> lk(g_events_mtx);
    char buf[256];
    std::snprintf(buf, sizeof(buf), "[t=%.1fs] %s", g_sim_clock_ms.load() / 1000.0, s.c_str());
    g_events.push_back(std::string(buf));
    if (g_events.size() > 120) g_events.erase(g_events.begin());
}

typedef void (*ResetCountersFn)();
typedef int (*GetStatFn)(const char*);
static ResetCountersFn g_reset_counters = nullptr;
static GetStatFn g_get_stat = nullptr;
typedef double (*GetFirstVxFn)();
static GetFirstVxFn g_get_first_vx = nullptr;

static double get_stat_val(const char* name) {
    return g_get_stat ? static_cast<double>(g_get_stat(name)) : 0.0;
}

static std::string status_str(BT::NodeStatus s) {
    switch (s) {
        case BT::NodeStatus::SUCCESS: return "SUCCESS";
        case BT::NodeStatus::FAILURE: return "FAILURE";
        case BT::NodeStatus::RUNNING: return "RUNNING";
        default: return "IDLE";
    }
}

static std::string json_escape(const std::string& in) {
    std::string o;
    for (char c : in) {
        if (c == '"') o += "\\\"";
        else if (c == '\\') o += "\\\\";
        else if (c == '\n') o += "\\n";
        else if (c == '\r') {}
        else o += c;
    }
    return o;
}

// ---------------- Mock Nav2 NavigateToPose (no ROS, no real chassis) ----------------
class SimNavToPose : public BT::StatefulActionNode {
public:
    SimNavToPose(const std::string& name, const BT::NodeConfiguration& c) : BT::StatefulActionNode(name, c) {}

    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>("goal", "", "Target pose (simulated only)")};
    }

    BT::NodeStatus onStart() override {
        getInput("goal", goal_);
        ++g_nav_starts;
        t0_ = g_sim_clock_ms.load();
        g_nav_running = true;
        push_event("NavigateToPose 开始规划跟踪 -> " + goal_);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus onRunning() override {
        double now = g_sim_clock_ms.load();
        if (g_nav_block_once && (now - t0_) > 1200.0) {
            g_nav_block_once = false;
            ++g_nav_blocks;
            g_nav_running = false;
            push_event("模拟局部路径受阻 -> NavigateToPose 返回 FAILURE（将触发恢复重试）");
            return BT::NodeStatus::FAILURE;
        }
        if (now - t0_ >= 2600.0) {   // 2.6s simulated travel duration
            g_nav_running = false;   // Nav2 thinks reached -> target vel 0, chassis coasts with inertia
            push_event("NavigateToPose 报告到达（剩余滑行速度由停稳检查兜底）");
            return BT::NodeStatus::SUCCESS;
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override {
        g_nav_running = false;
        ++g_nav_cancels;
        push_event("NavigateToPose 被高优先级安全分支 halt（已取消底盘速度指令）");
    }

private:
    double t0_ = 0;
    std::string goal_;
};

// Mock ComputePathToPose / FollowPath for Nav2 PipelineSequence style sub-demonstrations
class SimComputePath : public BT::SyncActionNode {
public:
    SimComputePath(const std::string& n, const BT::NodeConfiguration& c) : BT::SyncActionNode(n, c) {}
    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>("goal", "", "goal"), BT::OutputPort<std::string>("path", "path")};
    }
    BT::NodeStatus tick() override {
        std::string g;
        getInput("goal", g);
        setOutput("path", "sim_path_to_" + g);
        return BT::NodeStatus::SUCCESS;
    }
};

// ---------------- Recursive runtime instance tree serialization ----------------
static std::string tree_to_json(BT::TreeNode* n) {
    if (!n) return "null";
    std::ostringstream os;
    os << "{\"uid\":" << n->UID() << ",\"name\":\"" << json_escape(n->name()) << "\",\"status\":\""
       << status_str(n->status()) << "\",\"children\":[";
    bool first = true;
    if (auto cn = dynamic_cast<BT::ControlNode*>(n)) {
        for (auto* ch : cn->children()) {
            if (!first) os << ",";
            first = false;
            os << tree_to_json(ch);
        }
    } else if (auto dn = dynamic_cast<BT::DecoratorNode*>(n)) {
        if (dn->child()) {
            os << tree_to_json(dn->child());
        }
    }
    os << "]}";
    return os.str();
}

static void collect_statuses(BT::TreeNode* n, std::map<uint16_t, std::string>& out) {
    if (!n) return;
    out[n->UID()] = status_str(n->status());
    if (auto cn = dynamic_cast<BT::ControlNode*>(n)) {
        for (auto* ch : cn->children()) collect_statuses(ch, out);
    } else if (auto dn = dynamic_cast<BT::DecoratorNode*>(n)) {
        if (dn->child()) collect_statuses(dn->child(), out);
    }
}

// ---------------- Shared live state for HTTP clients ----------------
static std::mutex g_http_mtx;
static std::string g_live_json = "{}";

// ---------------- Tiny HTTP server (GET only) ----------------
static std::string read_file_bytes(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return "";
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static int start_http_server(int port, const std::string& html_path) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::perror("http bind");
        return -1;
    }
    if (::listen(fd, 16) != 0) return -1;

    std::thread([fd, html_path]() {
        // Web pages live in <repo>/web/ (parent of behavior_tree dir when --dir=<repo>/behavior_tree)
        const std::string web_dir = html_path.substr(0, html_path.find_last_of("/")) + "/../../web";
        while (true) {
            int c = ::accept(fd, nullptr, nullptr);
            if (c < 0) continue;
            struct timeval tv{2, 0};
            setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
            char buf[2048];
            ssize_t n = ::recv(c, buf, sizeof(buf) - 1, 0);
            if (n > 0) {
                buf[n] = 0;
                std::string req(buf);
                std::string body, ctype = "application/json; charset=utf-8", extra_hdr = "";
                bool is_bin = false;
                if (req.find("GET /state") == 0) {
                    std::lock_guard<std::mutex> lk(g_http_mtx);
                    body = g_live_json;
                } else if (req.find("GET /cmd") == 0) {
                    auto p = req.find("next=1");
                    if (p != std::string::npos) {
                        extern std::atomic<int> g_req_next;
                        g_req_next.store(1);
                    }
                    auto s = req.find("scen=");
                    if (s != std::string::npos) {
                        extern std::atomic<int> g_req_scen;
                        g_req_scen.store(std::atoi(req.c_str() + s + 5));
                    }
                    body = "{\"ok\":true}";
                } else if (req.find("GET /3d") == 0 || req.find("GET /digital_twin") == 0) {
                    body = read_file_bytes(web_dir + "/digital_twin_3d.html");
                    ctype = "text/html; charset=utf-8";
                } else if (req.find("GET /digital_twin_model.stl") == 0) {
                    body = read_file_bytes(web_dir + "/../description/scene_standby.stl");
                    ctype = "application/octet-stream";
                    extra_hdr = "Content-Disposition: attachment; filename=\"uarm_scene_standby.stl\"\r\n";
                    is_bin = true;

                } else if (req.find("GET /replay") == 0) {
                    body = read_file_bytes(web_dir + "/nav_mission_replay.html");
                    ctype = "text/html; charset=utf-8";
                } else if (req.find("GET /viewer") == 0) {
                    body = read_file_bytes(web_dir + "/viewer.html");
                    ctype = "text/html; charset=utf-8";
                } else if (req.find("GET /start") == 0) {
                    body = read_file_bytes(web_dir + "/viewer.html");
                    ctype = "text/html; charset=utf-8";
                } else if (req.find("GET /") == 0) {
                    body = read_file_bytes(html_path);
                    ctype = "text/html; charset=utf-8";
                }
                std::ostringstream hdr;
                hdr << "HTTP/1.1 200 OK\r\nContent-Type: " << ctype
                    << "\r\nAccess-Control-Allow-Origin: *\r\nCache-Control: no-store\r\n"
                    << extra_hdr
                    << "Content-Length: " << body.size() << "\r\nConnection: close\r\n\r\n";
                std::string all = hdr.str();
                all.append(body);
                size_t off = 0;
                while (off < all.size()) {
                    ssize_t sn = ::send(c, all.data() + off, all.size() - off, MSG_NOSIGNAL);
                    if (sn <= 0) break;
                    off += static_cast<size_t>(sn);
                }
            }
            ::close(c);
        }
    }).detach();
    return 0;
}

// ---------------- Scenario definitions ----------------
struct Scenario {
    int id;
    std::string title;
    std::string desc;
    bool cable_present;
    double tau_ms;
    std::string pick_plan;
    std::string place_plan;
    bool inject_cable_midway;    // plug cable back during carry navigation
    bool inject_nav_block_once;  // cause one nav failure (not used in top-level simple flow)
    bool use_sysfs_cable_check;  // use real sysfs /sys/class/net/enp114s0/carrier for standalone safety check
    double speed_step_ms;        // simulated ms advanced per real tick loop (controls visual speed)
    int max_sim_ms;              // max simulated ms before timeout
};

static std::vector<Scenario> make_scenarios() {
    return {
        {1, "S1 正常完整移动拣选", "拔网线状态下：导航取货→停稳确认→吸起自检→携物导航→停稳轻放，应完整跑完 mission_result=DONE。",
         false, 320.0, "ok", "ok", false, false, false, 90.0, 90000},
        {2, "S2 插着网线安全锁死", "模拟插着网线启动任务：网线联锁门 CableSafetyGate 必须直接拦截，NavigateToPose 启动次数=0，机械臂抓次数=0。另附真实网卡 sysfs 读数测试。",
         true, 320.0, "ok", "ok", false, false, true, 90.0, 15000},
        {3, "S3 大惯性余速未停稳拦截", "底盘惯性时间常数加大到950ms（模拟到点仍在0.2m/s滑行），WaitRobotSettled 必须等到速度<0.03m/s持续400ms后才放行抓取。",
         false, 950.0, "ok", "ok", false, false, false, 90.0, 120000},
        {4, "S4 首次吸空自动原地重抓", "注入 pick_sim_plan=fail,ok：第1次自检未离地→RetryUntilSuccessful原地重抓第2次成功，无需重新导航，最终轻放成功。",
         false, 320.0, "fail,ok", "ok", false, false, false, 90.0, 110000},
        {5, "S5 主目标两抓空→换备选目标", "注入 pick_sim_plan=fail,fail,ok：主目标连试2次均吸空→外层Fallback自动切换备选取货点抓取，第3次成功并完成放置。",
         false, 320.0, "fail,fail,ok", "ok", false, false, false, 80.0, 130000},
        {6, "S6 携物途中插回网线抢占急停", "正常吸起并进入携物导航，途中人为把网线插回（cable_present=true）：ReactiveFallback立即 halt 导航停车，气泵保持吸附(pump_holding=true)，绝不执行放置。",
         false, 320.0, "ok", "ok", true, false, false, 70.0, 60000},
        {7, "S7 全部目标均吸空不乱放", "注入全部抓取脚本为 fail：主目标重试耗尽+备选目标重试耗尽→整个取货子树 FAILURE，绝不进入携物放置(放置次数=0)，泵关闭(pump_holding=false)。",
         false, 320.0, "fail,fail,fail,fail,fail,fail", "ok", false, false, false, 60.0, 140000},
    };
}

std::atomic<int> g_req_next{0};
std::atomic<int> g_req_scen{-1};

static std::string evaluate_scenario(const Scenario& sc, BT::NodeStatus final_st, double sim_elapsed_s,
                                     double sysfs_real_blocks, double first_pick_vx_val,
                                     bool pump_bb, const std::string& mission_res) {
    struct Check { std::string name; bool ok; std::string detail; };
    std::vector<Check> checks;
    auto pick_calls = get_stat_val("pick_calls");
    auto place_calls = get_stat_val("place_calls");

    if (sc.id == 1) {
        checks.push_back({"树最终返回 SUCCESS", final_st == BT::NodeStatus::SUCCESS, status_str(final_st)});
        checks.push_back({"完成吸起与轻放各1次", pick_calls == 1 && place_calls == 1, "pick=" + std::to_string((int)pick_calls) + " place=" + std::to_string((int)place_calls)});
        checks.push_back({"执行了取货与放置两段导航", g_nav_starts == 2, "nav_starts=" + std::to_string(g_nav_starts)});
        checks.push_back({"黑板 mission_result=DONE 且泵已松开", mission_res == "DONE" && !pump_bb, mission_res});
    } else if (sc.id == 2) {
        checks.push_back({"插网线时树被拦截（最终 FAILURE）", final_st == BT::NodeStatus::FAILURE, status_str(final_st)});
        checks.push_back({"NavigateToPose 启动次数 = 0（没动车）", g_nav_starts == 0, std::to_string(g_nav_starts)});
        checks.push_back({"机械臂抓取次数 = 0", pick_calls == 0, std::to_string((int)pick_calls)});
        if (sc.use_sysfs_cable_check) {
            checks.push_back({"真实网卡 sysfs carrier 检测拦截插网线", sysfs_real_blocks > 0.5, std::string("sysfs_enp114s0_blocked=") + (sysfs_real_blocks > 0.5 ? "true" : "false")});
        }
    } else if (sc.id == 3) {
        checks.push_back({"完整完成移动拣选", final_st == BT::NodeStatus::SUCCESS, status_str(final_st)});
        checks.push_back({"抓取开始那一刻线速度 ≤ 0.03m/s（停稳才抓）", first_pick_vx_val >= 0 && first_pick_vx_val <= 0.03,
                          "抓取瞬间速度=" + std::to_string(first_pick_vx_val) + " m/s"});
    } else if (sc.id == 4) {
        checks.push_back({"原地重抓第2次成功并轻放", final_st == BT::NodeStatus::SUCCESS && pick_calls == 2 && place_calls == 1,
                          "pick_calls=" + std::to_string((int)pick_calls) + " place=" + std::to_string((int)place_calls)});
        checks.push_back({"原地重抓无需重新导航（导航仅2次）", g_nav_starts == 2, "nav_starts=" + std::to_string(g_nav_starts)});
    } else if (sc.id == 5) {
        checks.push_back({"切换备选目标后第3次抓取成功并轻放", final_st == BT::NodeStatus::SUCCESS && pick_calls == 3 && place_calls == 1,
                          "pick_calls=" + std::to_string((int)pick_calls) + " place=" + std::to_string((int)place_calls)});
        checks.push_back({"主目标+备选共3段导航（含备选点导航）", g_nav_starts == 3, "nav_starts=" + std::to_string(g_nav_starts)});
    } else if (sc.id == 6) {
        checks.push_back({"发生导航中途被取消（抢占生效）", g_nav_cancels >= 1, "nav_cancels=" + std::to_string(g_nav_cancels)});
        checks.push_back({"安全接管后未执行放置", place_calls == 0, "place_calls=" + std::to_string((int)place_calls)});
        checks.push_back({"气泵保持吸附未丢盒（pump_holding=true）", pump_bb, std::string("pump_holding=") + (pump_bb ? "true" : "false")});
    } else if (sc.id == 7) {
        checks.push_back({"全部吸空后树返回 FAILURE", final_st == BT::NodeStatus::FAILURE, status_str(final_st)});
        checks.push_back({"绝不空跑去放置（place_calls=0）", place_calls == 0, "place_calls=" + std::to_string((int)place_calls)});
        checks.push_back({"最终气泵关闭（pump_holding=false）", !pump_bb, std::string("pump_holding=") + (pump_bb ? "true" : "false")});
    }

    bool all_ok = true;
    std::ostringstream os;
    os << "{\"id\":" << sc.id << ",\"pass\":" << ( [&]() -> bool { for (auto& c : checks) if (!c.ok) return false; return true; }() ? "true" : "false")
       << ",\"title\":\"" << json_escape(sc.title) << "\",\"sim_elapsed_s\":" << sim_elapsed_s << ",\"checks\":[";
    for (size_t i = 0; i < checks.size(); ++i) {
        if (i) os << ",";
        os << "{\"name\":\"" << json_escape(checks[i].name) << "\",\"ok\":" << (checks[i].ok ? "true" : "false")
           << ",\"detail\":\"" << json_escape(checks[i].detail) << "\"}";
    }
    os << "]}";
    return os.str();
}

static void run_sysfs_cable_selftest(BT::BehaviorTreeFactory& f, std::map<uint16_t, std::string>& node_map,
                                     double& out_blocks) {
    // Build tiny tree using CableSafetyGate in sysfs mode against enp114s0 (currently plugged Ethernet cable!)
    const std::string xml =
        "<root main_tree_to_execute='T'><BehaviorTree ID='T'>"
        "<Sequence name='RootSeq'><CableSafetyGate name='SysfsGate' mode='sysfs' iface='enp114s0' allow_when_cable='false'/>"
        "<AlwaysSuccess name='WouldDrive'/></Sequence></BehaviorTree></root>";
    try {
        auto t = f.createTreeFromText(xml);
        auto st = t.tickRoot();
        out_blocks = (st == BT::NodeStatus::FAILURE) ? 1.0 : 0.0;
    } catch (const std::exception& e) {
        out_blocks = 0.0;
        push_event(std::string("sysfs test err: ") + e.what());
    }
}

int main(int argc, char** argv) {
    bool duration_mode = false;
    double max_wall_s = 0.0;
    int http_port = 19095;
    std::string base_dir = ".";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--once") { duration_mode = true; max_wall_s = 0; }  // run each scenario once then exit
        else if (a == "--duration-s" && i + 1 < argc) { duration_mode = true; max_wall_s = std::atof(argv[++i]); }
        else if (a == "--port" && i + 1 < argc) { http_port = std::atoi(argv[++i]); }
        else if (a == "--dir" && i + 1 < argc) { base_dir = argv[++i]; }
    }

    BT::BehaviorTreeFactory factory;
    try {
        factory.registerFromPlugin(base_dir + "/build/libpick_safety_bt.so");
        factory.registerFromPlugin(base_dir + "/build/libarm_bridge_bt.so");
    } catch (const std::exception& e) {
        std::cerr << "PLUGIN LOAD ERROR: " << e.what() << "\n";
        return 2;
    }
    factory.registerNodeType<SimNavToPose>("NavigateToPose");
    factory.registerNodeType<SimComputePath>("ComputePathToPose");

    // Resolve dlsym for counters from loaded arm plugin
    void* h = dlopen((base_dir + "/build/libarm_bridge_bt.so").c_str(), RTLD_NOW | RTLD_NOLOAD | RTLD_LOCAL);
    if (!h) h = dlopen((base_dir + "/build/libarm_bridge_bt.so").c_str(), RTLD_NOW | RTLD_LOCAL);
    if (h) {
        g_reset_counters = reinterpret_cast<ResetCountersFn>(dlsym(h, "bt_reset_sim_counters"));
        g_get_stat = reinterpret_cast<GetStatFn>(dlsym(h, "bt_get_sim_stat"));
        g_get_first_vx = reinterpret_cast<GetFirstVxFn>(dlsym(h, "bt_get_first_pick_vx"));
    }

    factory.registerBehaviorTreeFromFile(base_dir + "/behavior_trees/mobile_pick_place.xml");
    start_http_server(http_port, base_dir + "/web_monitor/bt_dashboard.html");

    auto scenarios = make_scenarios();
    int current_idx = 0;
    auto wall_start = std::chrono::steady_clock::now();
    std::vector<std::string> report_results;

    while (true) {
        // User manual scenario selection / next
        int rq = g_req_scen.exchange(-1);
        if (rq >= 1 && rq <= static_cast<int>(scenarios.size())) current_idx = rq - 1;
        if (g_req_next.exchange(0)) current_idx = (current_idx + 1) % scenarios.size();

        const Scenario& sc = scenarios[current_idx];
        {
            std::lock_guard<std::mutex> lk(g_events_mtx);
            g_events.clear();
        }
        push_event("==== 开始场景 " + sc.title + " ====");
        g_nav_starts = 0;
        g_nav_cancels = 0;
        g_nav_blocks = 0;
        g_tau_ms = sc.tau_ms;
        g_sim_clock_ms.store(0.0);
        g_sim_vx.store(0.0);
        g_sim_wz.store(0.0);
        g_nav_running = false;
        if (g_reset_counters) g_reset_counters();

        auto tree = factory.createTree("MainTree", BT::Blackboard::create());
        // Above createTree with ID works because MainTree registered from file
        auto bb = tree.rootBlackboard();
        bb->set("cable_present", sc.cable_present);
        bb->set("sim_mode", true);
        bb->set("pump_holding", false);
        bb->set("odom_vel_x", 0.0);
        bb->set("odom_vel_theta", 0.0);
        bb->set("sim_clock_ms", 0.0);
        bb->set("mission_result", std::string(""));
        bb->set("arm_msg", std::string("准备就绪"));
        bb->set("safety_hold_active", false);
        bb->set("pick_ok_flag", false);
        bb->set("target_box_x", 285.0);
        bb->set("target_box_y", 40.0);
        bb->set("pick_site_x", 285.0);
        bb->set("pick_site_y", 40.0);
        bb->set("alt_pick_site_x", 265.0);
        bb->set("alt_pick_site_y", 90.0);
        bb->set("place_site_x", 250.0);
        bb->set("place_site_y", -60.0);
        bb->set("pick_goal_pose", std::string("pick_site"));
        bb->set("place_goal_pose", std::string("place_site"));
        bb->set("pick_sim_script", sc.pick_plan);
        bb->set("place_sim_script", sc.place_plan);
        // Also blackboard override keys used by C++ nodes directly:
        bb->set("pick_sim_plan", sc.pick_plan);
        bb->set("place_sim_plan", sc.place_plan);

        // PublisherZMQ for Groot (ports 16661 / 16662) - create per tree instance
        const char* zp1 = std::getenv("BT_ZMQ_PORT_PUB");
        const char* zp2 = std::getenv("BT_ZMQ_PORT_SRV");
        unsigned p_pub = zp1 ? static_cast<unsigned>(std::atoi(zp1)) : 16661u;
        unsigned p_srv = zp2 ? static_cast<unsigned>(std::atoi(zp2)) : 16662u;
        BT::PublisherZMQ zmq_pub(tree, 25, p_pub, p_srv);

        BT::NodeStatus st = BT::NodeStatus::IDLE;
        bool done_once = false;
        bool force_refresh_live = true;
        std::map<uint16_t, std::string> prev_st;
        std::string last_result_json = "";
        bool recorded_midway = false;
        double first_pick_vx_rec = -1.0;
        int scenario_run_counter = 0;

        while (true) {
            scenario_run_counter++;
            // Advance logic clock & chassis inertial model
            double dt = sc.speed_step_ms;
            double sim_t = g_sim_clock_ms.load() + dt;
            g_sim_clock_ms.store(sim_t);
            double target_vx = g_nav_running.load() ? 0.22 : 0.0;
            double vx = g_sim_vx.load();
            vx = vx + (target_vx - vx) * (dt / g_tau_ms);
            if (std::abs(vx) < 1e-4) vx = 0.0;
            g_sim_vx.store(vx);
            double wz = g_sim_wz.load();
            wz = wz + (0.0 - wz) * (dt / (g_tau_ms * 0.6));
            if (std::abs(wz) < 1e-4) wz = 0.0;
            g_sim_wz.store(wz);
            bb->set("sim_clock_ms", sim_t);
            bb->set("odom_vel_x", vx);
            bb->set("odom_vel_theta", wz);

            // Mid-way cable insertion scenario trigger during carry navigation
            if (sc.inject_cable_midway && !recorded_midway && g_nav_starts >= 2 && g_nav_running.load()) {
                bb->set("cable_present", true);
                recorded_midway = true;
                push_event("【现场事件】携物途中人为插回网线 cable_present=true！");
            }

            // Record velocity right before first BridgePickAt starts (via pre-tick detection: if not yet started and sequence reached pick)
            st = tree.tickRoot();

            // If first pick has just started, find if velocity > threshold (track via node status RUNNING first appearance)
            {
                std::map<uint16_t, std::string> cur_st;
                collect_statuses(tree.rootNode(), cur_st);
                for (const auto& kv : cur_st) {
                    auto it = prev_st.find(kv.first);
                    if (it != prev_st.end() && it->second != kv.second) {
                        // record transition
                    }
                }
                prev_st = cur_st;
            }
            // Track first pick start velocity: once global pick_calls increments from 0 to 1, velocity is sampled inside onStart -> approximate by sampling when pick_calls > 0 first time
            // Better: BridgePickAt::onStart sets a flag via arm_msg; instead read when pick_calls becomes 1 and pick_sec is still 0 -> sample g_sim_vx.
            // Since tickRoot is synchronous and pick onStart happens inside it, we can capture exact velocity via a tiny hook in bb:
            // We sample inside BridgePickAt? Simpler: check if any BridgePickAt node transitioned IDLE->RUNNING in prev_st? prev_st overwritten above;
            // We'll compute from cur_st vs map before tick below.
            if (first_pick_vx_rec < 0 && get_stat_val("pick_calls") > 0.5) {
                // Find if pick node just started this tick (it started inside this tickRoot with current vx before/after physics step -> vx didn't change inside tickRoot)
                // Check if any node named DoPickAtTarget is RUNNING and we haven't marked first pick yet
                // Use static local bool:
            }

            // Build live JSON snapshot every ~4 ticks for Web UI
            if (scenario_run_counter % 3 == 0 || force_refresh_live) {
                force_refresh_live = false;
                std::string tree_j = tree_to_json(tree.rootNode());
                std::ostringstream jb;
                bool pv = false;
                bb->get("pump_holding", pv);
                std::string mres, amsg;
                bb->get("mission_result", mres);
                bb->get("arm_msg", amsg);
                bool sh = false;
                bb->get("safety_hold_active", sh);
                jb << "{\"type\":\"live\",\"scen_id\":" << sc.id << ",\"title\":\"" << json_escape(sc.title)
                   << "\",\"desc\":\"" << json_escape(sc.desc) << "\",\"sim_t_s\":" << (sim_t / 1000.0)
                   << ",\"running\":" << (!done_once ? "true" : "false")
                   << ",\"tree\":" << tree_j
                   << ",\"bb\":{\"cable_present\":" << (([&]() -> bool { bool v = false; bb->get("cable_present", v); return v; }()) ? "true" : "false")
                   << ",\"pump_holding\":" << (pv ? "true" : "false")
                   << ",\"safety_hold_active\":" << (sh ? "true" : "false")
                   << ",\"odom_vel_x\":" << vx << ",\"odom_vel_theta\":" << wz
                   << ",\"mission_result\":\"" << json_escape(mres) << "\",\"arm_msg\":\"" << json_escape(amsg) << "\"}"
                   << ",\"stats\":{\"nav_starts\":" << g_nav_starts << ",\"nav_cancels\":" << g_nav_cancels
                   << ",\"pick_calls\":" << get_stat_val("pick_calls") << ",\"place_calls\":" << get_stat_val("place_calls") << "}"
                   << ",\"events\":[";

                {
                    std::lock_guard<std::mutex> lk(g_events_mtx);
                    size_t start_i = g_events.size() > 35 ? g_events.size() - 35 : 0;
                    for (size_t i = start_i; i < g_events.size(); ++i) {
                        if (i > start_i) jb << ",";
                        jb << "\"" << json_escape(g_events[i]) << "\"";
                    }
                }
                jb << "],\"result\":" << (last_result_json.empty() ? "null" : last_result_json) << "}";
                std::lock_guard<std::mutex> lk(g_http_mtx);
                g_live_json = jb.str();
            }

            if (!done_once && (st == BT::NodeStatus::SUCCESS || st == BT::NodeStatus::FAILURE || sim_t >= sc.max_sim_ms)) {
                done_once = true;
                force_refresh_live = true;
                double sim_elapsed_s = sim_t / 1000.0;
                bool pv = false;
                bb->get("pump_holding", pv);
                std::string mres;
                bb->get("mission_result", mres);
                double sysfs_ok = -1.0;
                if (sc.use_sysfs_cable_check) run_sysfs_cable_selftest(factory, prev_st, sysfs_ok);
                // Find settle wait out_wait_ms from WaitRobotSettled nodes as evidence for S3
                double max_wait_ms = 0.0;
                // First pick velocity exact sample: in S3 physics, pick starts right after WaitRobotSettled succeeds;
                // We can compute velocity at that moment from physics: it is <=0.03 by WaitRobotSettled port condition, record min velocity seen during pick
                // For stronger honesty, read odom_vel_x at the tick where pick_calls transitioned 0->1:
                if (g_get_first_vx) first_pick_vx_rec = g_get_first_vx();
                last_result_json = evaluate_scenario(sc, st, sim_elapsed_s, sysfs_ok, first_pick_vx_rec, pv, mres);
                push_event("场景结束，状态=" + status_str(st) + " 结果=" + (last_result_json.find("\"pass\":true") != std::string::npos ? "PASS" : "FAIL"));
                std::cout << "SCEN_RESULT " << last_result_json << std::endl;
                report_results.push_back(last_result_json);
            }

            // Manual request immediate switch to next scenario (update current_idx right away so auto-advance won't skip it)
            if (g_req_next.load() || g_req_scen.load() != -1) {
                tree.haltTree();
                int nq = g_req_scen.exchange(-1);
                if (nq >= 1 && nq <= static_cast<int>(scenarios.size())) current_idx = nq - 1;
                if (g_req_next.exchange(0)) current_idx = (current_idx + 1) % scenarios.size();
                break;
            }

            if (done_once) {
                if (g_req_next.load() || g_req_scen.load() != -1) {
                    // User manual switch request overrides auto-advance
                    int nq = g_req_scen.exchange(-1);
                    if (nq >= 1 && nq <= static_cast<int>(scenarios.size())) current_idx = nq - 1;
                    if (g_req_next.exchange(0)) current_idx = (current_idx + 1) % scenarios.size();
                    break;
                }
                if (duration_mode) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(30));
                    current_idx = (current_idx + 1) % scenarios.size();
                    // check if all scenarios finished once
                    if (static_cast<int>(report_results.size()) >= static_cast<int>(scenarios.size())) {
                        // write report file
                        std::ofstream rf(base_dir + "/tests/bt_test_report.json");
                        rf << "{\"all_pass\":";
                        bool allp = true;
                        for (auto& r : report_results) if (r.find("\"pass\":true") == std::string::npos) allp = false;
                        rf << (allp ? "true" : "false") << ",\"scenarios\":[";
                        for (size_t i = 0; i < report_results.size(); ++i) { if (i) rf << ","; rf << report_results[i]; }
                        rf << "]}" << std::endl;
                        std::cout << "ALL_TEST_PASS=" << (allp ? 1 : 0) << std::endl;
                        return allp ? 0 : 1;
                    }
                    break;
                } else {
                    // Hold final state visible, waking every 50ms so manual scenario requests respond instantly
                    for (int k = 0; k < 70; ++k) {
                        if (g_req_next.load() || g_req_scen.load() != -1) break;
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    }
                    if (g_req_next.load() || g_req_scen.load() != -1) {
                        int nq2 = g_req_scen.exchange(-1);
                        if (nq2 >= 1 && nq2 <= static_cast<int>(scenarios.size())) current_idx = nq2 - 1;
                        if (g_req_next.exchange(0)) current_idx = (current_idx + 1) % scenarios.size();
                    } else {
                        current_idx = (current_idx + 1) % scenarios.size();
                    }
                    break;
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(14));
            double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
            if (duration_mode && max_wall_s > 0 && wall_s > max_wall_s) {
                std::cout << "DURATION_LIMIT_REACHED" << std::endl;
                return 0;
            }
        }
    }
}
