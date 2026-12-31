#include <behaviortree_cpp_v3/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

static int run_all(int argc, char** argv) {
    std::string so = argc > 1 ? argv[1] : "";
    BT::BehaviorTreeFactory f;
    f.registerFromPlugin(so);
    auto bb = BT::Blackboard::create();

    auto run_node = [&](const std::string& xml, int max_ms, int* el_ms) {
        std::string full = "<root main_tree_to_execute='M'><BehaviorTree ID='M'>" + xml + "</BehaviorTree></root>";
        auto t = f.createTreeFromText(full, bb);
        auto t0 = std::chrono::steady_clock::now();
        while (true) {
            auto st = t.tickRoot();
            int el = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                          std::chrono::steady_clock::now() - t0).count());
            if (st != BT::NodeStatus::RUNNING || el >= max_ms) {
                if (el_ms) *el_ms = el;
                return st;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    };

    int ms = 0;
    // A: Phase 1 robot is moving at vx=0.35 (publisher does that for 1.5s from start) -> must stay RUNNING for >=1.2s window
    auto stA = run_node("<RosOdomSettled odom_topic='/odom' dwell_ms='200' timeout_ms='1100' max_lin_vel='0.03'/>", 1200, &ms);
    bool a_ok = (stA == BT::NodeStatus::FAILURE && ms >= 1050);
    std::printf("%s ROSODOM_A moving_window_fail_closed st=%d elapsed_ms=%d (robot moving at 0.35m/s -> must NOT report settled!)\n",
                a_ok ? "PASS" : "FAIL", (int)stA, ms);

    // B: Wait until Python publisher signals robot has actually stopped (/tmp/odom_robot_still.flag) -> then settle!
    for (int i = 0; i < 200; ++i) {
        if (std::ifstream("/tmp/odom_robot_still.flag").good()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    ms = 0;
    auto stB = run_node("<RosOdomSettled odom_topic='/odom' dwell_ms='300' timeout_ms='2000' max_lin_vel='0.03' out_wait_ms='{w}'/>", 2300, &ms);
    double w = 0; bb->get("w", w);
    bool b_ok = (stB == BT::NodeStatus::SUCCESS && w >= 290 && w < 900);
    std::printf("%s ROSODOM_B stop_then_settle st=%d wait_out=%.1f elapsed_ms=%d (expect SUCCESS ~300-500ms)\n",
                b_ok ? "PASS" : "FAIL", (int)stB, w, ms);

    // C: Deterministic handshake: signal Python publisher to STOP publishing NOW, verify stale odom is never treated as v=0!
    {
        FILE* f = std::fopen("/tmp/odom_stop_now.flag", "w");
        if (f) { std::fprintf(f, "stop\n"); std::fclose(f); }
    }
    ms = 0;
    auto stC = run_node("<RosOdomSettled odom_topic='/odom' dwell_ms='250' timeout_ms='1500' stale_ms='120'/>", 1800, &ms);
    bool c_ok = (stC == BT::NodeStatus::FAILURE && ms >= 1400);
    std::printf("%s ROSODOM_C stale_odom_fail_closed st=%d elapsed_ms=%d (publisher stopped on signal -> must time out FAILURE, not pretend v=0!)\n",
                c_ok ? "PASS" : "FAIL", (int)stC, ms);

    std::fflush(stdout);
    std::fflush(stdout);
    return (a_ok && b_ok && c_ok) ? 0 : 1;
}

int main(int argc, char** argv) {
    char arg0[] = "ros_odom_bt_test";
    char* argv_clean[] = {arg0, nullptr};
    int argc_clean = 1;
    rclcpp::init(argc_clean, argv_clean);
    try {
        int rc = run_all(argc, argv);
        std::_Exit(rc);
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        std::fflush(stdout);
        std::_Exit(3);
    }
}
