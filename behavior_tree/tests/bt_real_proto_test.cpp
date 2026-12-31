// Protocol verification for BridgePickAt / BridgePlaceAt in REAL mode (sim_mode=false) against mock WS bridge on 19092.
#include <behaviortree_cpp_v3/bt_factory.h>
#include <iostream>
#include <chrono>
#include <thread>

int main(int argc, char** argv) {
    std::string dir = argc > 1 ? argv[1] : ".";
    BT::BehaviorTreeFactory f;
    f.registerFromPlugin(dir + "/libarm_bridge_bt.so");

    const std::string xml = R"(<root main_tree_to_execute="T">
      <BehaviorTree ID="T">
        <Sequence name="S">
          <BridgePickAt name="P" x="255.0" y="-20.0" use_xy="true" sim_mode="false" bridge_host="127.0.0.1" bridge_port="19092" timeout_ms="10000" lift_verified="{lv}" pump_holding="{ph}" arm_msg="{msg}"/>
          <BridgePlaceAt name="L" x="240.0" y="10.0" use_xy="true" sim_mode="false" bridge_host="127.0.0.1" bridge_port="19092" timeout_ms="10000" place_ok="{pok}" pump_holding="{ph}" arm_msg="{msg}"/>
        </Sequence>
      </BehaviorTree>
    </root>)";

    f.registerBehaviorTreeFromText(xml);
    auto tree = f.createTree("T", BT::Blackboard::create());
    auto bb = tree.rootBlackboard();
    bb->set("lv", false);
    bb->set("pok", false);
    bb->set("ph", false);
    bb->set("msg", std::string("init"));

    BT::NodeStatus st = BT::NodeStatus::RUNNING;
    int ticks = 0;
    auto t0 = std::chrono::steady_clock::now();
    while (st == BT::NodeStatus::RUNNING && ticks < 500) {
        st = tree.tickRoot();
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        ++ticks;
    }
    double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    bool lv = false, pok = false, ph = false;
    std::string msg;
    bb->get("lv", lv);
    bb->get("pok", pok);
    bb->get("ph", ph);
    bb->get("msg", msg);
    bool ok = (st == BT::NodeStatus::SUCCESS && lv && pok && !ph);
    std::cout << "REAL_PROTO_RESULT state=" << (st == BT::NodeStatus::SUCCESS ? "SUCCESS" : "OTHER")
              << " lv=" << lv << " pok=" << pok << " final_ph=" << ph
              << " wall_s=" << wall_s << " msg=" << msg << " PASS=" << (ok ? 1 : 0) << std::endl;
    return ok ? 0 : 1;
}
