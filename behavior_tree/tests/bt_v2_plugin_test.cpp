// Comprehensive tests for v2 BT plugins (safety gates, settle node, bridge pick protocol, AcquireBridgeTarget).
// Loads plugins via factory.registerFromPlugin (same mechanism as Nav2 bt_navigator plugin_lib_names).
#include <behaviortree_cpp_v3/bt_factory.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

struct TestRes {
    std::string name;
    bool ok;
    std::string detail;
};

static std::vector<TestRes> g_res;

static void check(const std::string& name, bool ok, const std::string& detail = "") {
    g_res.push_back({name, ok, detail});
    std::printf("%s | %s | %s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.c_str());
    std::fflush(stdout);
}

static BT::NodeStatus tick_loop(BT::Tree& tree, int max_ms, int sleep_ms, int* elapsed_ms = nullptr) {
    auto t0 = std::chrono::steady_clock::now();
    BT::NodeStatus st = BT::NodeStatus::RUNNING;
    while (true) {
        st = tree.tickRoot();
        int el = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - t0).count());
        if (st != BT::NodeStatus::RUNNING || el >= max_ms) {
            if (elapsed_ms) *elapsed_ms = el;
            return st;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
    }
}

static BT::Tree make_tree(BT::BehaviorTreeFactory& f, const std::string& body_xml, BT::Blackboard::Ptr bb) {
    std::string xml = "<root main_tree_to_execute='Main'><BehaviorTree ID='Main'>" + body_xml + "</BehaviorTree></root>";
    return f.createTreeFromText(xml, bb);
}

int main(int argc, char** argv) {
    std::string dir = argc > 1 ? argv[1] : "./";
    BT::BehaviorTreeFactory f;
    f.registerFromPlugin(dir + "/libpick_safety_bt.so");
    f.registerFromPlugin(dir + "/libarm_bridge_bt.so");
    std::printf("Plugins loaded from %s\n", dir.c_str());

    // T1: CableSafetyGate blackboard mode WITHOUT explicit cable_present port remap -> must read blackboard key!
    {
        auto bb = BT::Blackboard::create();
        bb->set("cable_present", true);
        auto t = make_tree(f, "<CableSafetyGate mode='blackboard'/>", bb);
        int ms = 0;
        auto st = tick_loop(t, 500, 10, &ms);
        check("T1 CableGate 无显式端口映射时读黑板 cable_present=true -> FAILURE", st == BT::NodeStatus::FAILURE);
    }
    // T2: blackboard cable_present=false -> SUCCESS
    {
        auto bb = BT::Blackboard::create();
        bb->set("cable_present", false);
        auto t = make_tree(f, "<CableSafetyGate mode='blackboard'/>", bb);
        auto st = tick_loop(t, 500, 10);
        check("T2 CableGate 黑板 cable_present=false -> SUCCESS", st == BT::NodeStatus::SUCCESS);
    }
    // T3: blackboard missing key -> fail-safe FAILURE
    {
        auto bb = BT::Blackboard::create();
        auto t = make_tree(f, "<CableSafetyGate mode='blackboard'/>", bb);
        auto st = tick_loop(t, 500, 10);
        check("T3 CableGate 黑板缺键 -> fail-safe FAILURE", st == BT::NodeStatus::FAILURE);
    }
    // T4: explicit remap cable_present="{my_c}" reads my_c key
    {
        auto bb = BT::Blackboard::create();
        bb->set("my_c", true);
        auto t = make_tree(f, "<CableSafetyGate mode='blackboard' cable_present='{my_c}'/>", bb);
        auto st = tick_loop(t, 500, 10);
        check("T4 CableGate 显式映射 {my_c}=true -> FAILURE", st == BT::NodeStatus::FAILURE);
    }
    // T5: WaitRobotSettled with NO velocity source & require_vel_source=true -> immediate FAILURE
    {
        auto bb = BT::Blackboard::create();
        auto t = make_tree(f, "<WaitRobotSettled dwell_ms='100' timeout_ms='500'/>", bb);
        int ms = 0;
        auto st = tick_loop(t, 600, 10, &ms);
        check("T5 WaitRobotSettled 无任何速度源 -> fail-closed FAILURE（不假装静止）",
              st == BT::NodeStatus::FAILURE, "elapsed_ms=" + std::to_string(ms));
    }
    // T6: WaitRobotSettled reads blackboard velocity key (no port remap) and waits for real stop
    {
        auto bb = BT::Blackboard::create();
        bb->set("odom_vel_x", 0.20);
        bb->set("odom_vel_theta", 0.0);
        auto t = make_tree(f, "<WaitRobotSettled dwell_ms='120' timeout_ms='1500'/>", bb);
        // run first tick to verify RUNNING while moving
        auto st0 = t.tickRoot();
        auto t0 = std::chrono::steady_clock::now();
        std::thread th([&]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            bb->set("odom_vel_x", 0.0);
        });
        int ms = 0;
        auto st = tick_loop(t, 2000, 15, &ms);
        th.join();
        check("T6 WaitRobotSettled 无端口映射时正确读黑板速度并在停稳后 SUCCESS",
              st0 == BT::NodeStatus::RUNNING && st == BT::NodeStatus::SUCCESS && ms >= 280,
              "init=" + std::string(st0 == BT::NodeStatus::RUNNING ? "RUNNING" : "OTHER") +
                  " total_ms=" + std::to_string(ms));
    }
    // T7: AcquireBridgeTarget sim CSV selection logic
    {
        std::string csv = "150,0,100,200,0,1;300,10,250,390,1,0;260,120,255,397,1,1";
        // (a) default ranked -> prefers complete reachable box (u=255)
        auto bb = BT::Blackboard::create();
        auto t = make_tree(f, "<AcquireBridgeTarget sim_mode='true' sim_delay_ms='10' sim_boxes_csv='" + csv +
                                 "' found='{f}' target_u='{tu}' target_v='{tv}' target_x='{tx}'/>", bb);
        auto st = tick_loop(t, 500, 10);
        bool fu = false;
        double tu = 0, tv = 0;
        bb->get("f", fu); bb->get("tu", tu); bb->get("tv", tv);
        check("T7a AcquireBridgeTarget sim 默认排序选中完整可达盒(u=255)", st == BT::NodeStatus::SUCCESS && fu && tu == 255.0,
              "tu=" + std::to_string(tu));
    }
    {
        std::string csv = "150,0,100,200,0,1;300,10,250,390,1,0;260,120,255,397,1,1";
        // (b) use_ref near (300,10) -> picks incomplete reachable box1 at (300,10) (u=250)
        auto bb = BT::Blackboard::create();
        auto t = make_tree(f, "<AcquireBridgeTarget sim_mode='true' sim_delay_ms='10' use_ref='true' ref_x='300' ref_y='10' max_dist_mm='80' sim_boxes_csv='" + csv +
                                 "' found='{f}' target_u='{tu}'/>", bb);
        auto st = tick_loop(t, 500, 10);
        double tu = 0; bb->get("tu", tu);
        check("T7b AcquireBridgeTarget use_ref 搜索半径内最近盒(u=250)", st == BT::NodeStatus::SUCCESS && tu == 250.0);
    }
    {
        // (c) max_dist_mm too small -> FAILURE (not silently picking far box!)
        auto bb = BT::Blackboard::create();
        auto t = make_tree(f, "<AcquireBridgeTarget sim_mode='true' sim_delay_ms='10' use_ref='true' ref_x='0' ref_y='0' max_dist_mm='50' sim_boxes_csv='260,120,255,397,1,1' acq_msg='{m}'/>", bb);
        std::string m;
        auto st = tick_loop(t, 500, 10);
        bb->get("m", m);
        check("T7c AcquireBridgeTarget 超 max_dist_mm 拒绝远盒 -> FAILURE", st == BT::NodeStatus::FAILURE, m);
    }

    // Live network tests (only when --live passed)
    bool do_live = false;
    std::string exp_box_xy;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--live") do_live = true;
        if (a.rfind("--exp_xy=", 0) == 0) exp_box_xy = a.substr(9);
    }
    if (do_live) {
        double ex = 0, ey = 0;
        std::sscanf(exp_box_xy.c_str(), "%lf,%lf", &ex, &ey);
        // T8a: real bridge AcquireBridgeTarget auto ranked picks real reachable box (never S>500 background boxes!)
        {
            auto bb = BT::Blackboard::create();
            auto t = make_tree(f, "<AcquireBridgeTarget sim_mode='false' bridge_host='127.0.0.1' bridge_port='9092' found='{f}' target_x='{tx}' target_y='{ty}' target_u='{tu}' target_v='{tv}' acq_msg='{m}'/>", bb);
            int ms = 0;
            auto st = tick_loop(t, 6000, 15, &ms);
            bool fu = false; double tx = 0, ty = 0, tu = 0, tv = 0; std::string m;
            bb->get("f", fu); bb->get("tx", tx); bb->get("ty", ty); bb->get("tu", tu); bb->get("tv", tv); bb->get("m", m);
            check("T8a 真桥 AcquireBridgeTarget 选中真实可达盒而非超远背景盒", st == BT::NodeStatus::SUCCESS && fu && std::hypot(tx - ex, ty - ey) < 40.0,
                  m + " target=(" + std::to_string(tx) + "," + std::to_string(ty) + ") elapsed_ms=" + std::to_string(ms));
        }
        // T8b: real bridge ref search success near box
        {
            char xml[512];
            std::snprintf(xml, sizeof(xml), "<AcquireBridgeTarget sim_mode='false' use_ref='true' ref_x='%.1f' ref_y='%.1f' max_dist_mm='60' found='{f}' target_x='{tx}'/>", ex, ey);
            auto bb = BT::Blackboard::create();
            auto t = make_tree(f, xml, bb);
            auto st = tick_loop(t, 6000, 15);
            check("T8b 真桥 AcquireBridgeTarget 参考点半径 60mm 内命中 -> SUCCESS", st == BT::NodeStatus::SUCCESS);
        }
        // T8c: real bridge ref search too tight -> FAILURE
        {
            auto bb = BT::Blackboard::create();
            auto t = make_tree(f, "<AcquireBridgeTarget sim_mode='false' use_ref='true' ref_x='600' ref_y='600' max_dist_mm='80' found='{f}'/>", bb);
            auto st = tick_loop(t, 6000, 15);
            check("T8c 真桥 AcquireBridgeTarget 超搜索半径拒绝 -> FAILURE", st == BT::NodeStatus::FAILURE);
        }
        // T9a: Mock race-injection bridge on port 19093 -> stale idle telemetry flood after task_ack, real completion at ~1.2s with lv=false
        {
            auto bb = BT::Blackboard::create();
            auto t = make_tree(f, "<BridgePickAt sim_mode='false' bridge_host='127.0.0.1' bridge_port='19093' use_xy='false' u='255' v='397' timeout_ms='8000' lift_verified='{lv}' pick_sec='{ps}' arm_msg='{m}'/>", bb);
            int ms = 0;
            auto st = tick_loop(t, 10000, 10, &ms);
            bool lv = true; double ps = 0; std::string m;
            bb->get("lv", lv); bb->get("ps", ps); bb->get("m", m);
            check("T9a BridgePickAt 抗陈旧 idle 遥测洪峰竞态（不被秒判失败，等真实完成）", st == BT::NodeStatus::SUCCESS && ms > 900,
                  "elapsed_ms=" + std::to_string(ms) + " msg=" + m);
            check("T9b BridgePickAt lift_verified 输出真实映射桥 lift_verified=false", lv == false, std::string("lv=") + (lv ? "true" : "false"));
        }
        // T9c: require_verified=true with lv=false -> FAILURE
        {
            auto bb = BT::Blackboard::create();
            auto t = make_tree(f, "<BridgePickAt sim_mode='false' bridge_host='127.0.0.1' bridge_port='19093' use_xy='false' u='255' v='397' timeout_ms='8000' require_verified='true' lift_verified='{lv}'/>", bb);
            auto st = tick_loop(t, 10000, 10);
            bool lv = false; bb->get("lv", lv);
            check("T9c require_verified=true 且桥报 lift_verified=false -> FAILURE", st == BT::NodeStatus::FAILURE && lv == false);
        }
        // T9d: refusal task_ack ok=false (e.g. floor guard / already holding) -> FAILURE quickly
        {
            auto bb = BT::Blackboard::create();
            auto t = make_tree(f, "<BridgePickAt sim_mode='false' bridge_host='127.0.0.1' bridge_port='19093' use_xy='true' x='250' y='120' timeout_ms='5000' arm_msg='{m}'/>", bb);
            int ms = 0;
            auto st = tick_loop(t, 6000, 10, &ms);
            std::string m; bb->get("m", m);
            // Note: mock refuses only PICK_AT_XY when configured via env? We'll make mock refuse specific x=250 (or separate command)
            check("T9d 桥 task_ack ok:false 拒绝 -> 干净 FAILURE", st == BT::NodeStatus::FAILURE, "elapsed_ms=" + std::to_string(ms) + " msg=" + m);
        }
    }

    int passed = 0;
    for (const auto& r : g_res) if (r.ok) ++passed;
    std::printf("\nBT_V2_TEST_SUMMARY: %d/%d PASS\n", passed, static_cast<int>(g_res.size()));
    std::fflush(stdout);
    return (passed == static_cast<int>(g_res.size())) ? 0 : 1;
}
