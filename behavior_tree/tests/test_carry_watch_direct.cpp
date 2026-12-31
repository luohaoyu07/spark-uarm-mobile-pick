#include <behaviortree_cpp_v3/bt_factory.h>
#include <chrono>
#include <cstdio>
#include <thread>

int main(int argc, char** argv) {
    std::string dir = argv[1];
    BT::BehaviorTreeFactory f;
    f.registerFromPlugin(dir + "/libarm_bridge_bt.so");
    auto bb = BT::Blackboard::create();
    auto t = f.createTreeFromText(
        "<root main_tree_to_execute='M'><BehaviorTree ID='M'>"
        "<BridgeCarryWatch enabled='true' bridge_host='127.0.0.1' bridge_port='9092' interval_ms='300' stale_timeout_ms='2000' carry_msg='{m}'/>"
        "</BehaviorTree></root>", bb);
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) {
        auto st = t.tickRoot();
        std::string m = "(none)";
        try { bb->get("m", m); } catch (...) {}
        int ms = (int)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        std::printf("tick %d t=%dms status=%d msg=%s\n", i, ms, (int)st, m.c_str());
        std::fflush(stdout);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return 0;
}
