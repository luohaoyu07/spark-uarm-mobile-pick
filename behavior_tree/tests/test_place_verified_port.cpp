// Unit test for BridgePlaceAt require_place_verified & place_verified output against mock WS bridge on 127.0.0.1:19094.
#include <behaviortree_cpp_v3/bt_factory.h>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

struct R { std::string n; bool ok; std::string d; };
static std::vector<R> g;

static void ck(const std::string& n, bool ok, const std::string& d = "") {
    g.push_back({n, ok, d});
    std::printf("%s | %s | %s\n", ok ? "PASS" : "FAIL", n.c_str(), d.c_str());
    std::fflush(stdout);
}

int main(int argc, char** argv) {
    std::string dir = argc > 1 ? argv[1] : "./";
    BT::BehaviorTreeFactory f;
    f.registerFromPlugin(dir + "/libarm_bridge_bt.so");

    struct Case { const char* name; int u; bool req; BT::NodeStatus want; bool want_pv_out; const char* msg_sub; };
    std::vector<Case> cases = {
        {"P1 drop reported, default require_place_verified=false -> SUCCESS (backward compatible) but pv_out=false",
         101, false, BT::NodeStatus::SUCCESS, false, "未在目标位置"},
        {"P2 drop reported, require_place_verified=true -> FAILURE (catch transit drop in BT)",
         101, true, BT::NodeStatus::FAILURE, false, "require_place_verified=true"},
        {"P3 box verified arrived, require_place_verified=true -> SUCCESS",
         102, true, BT::NodeStatus::SUCCESS, true, "轻放完成"},
        {"P4 place_verified=null (check skipped e.g. arm stayed over place), require=true -> SUCCESS (no false kill)",
         103, true, BT::NodeStatus::SUCCESS, true, "轻放完成"},
        {"P5 legacy bridge without place_verified field, require=true -> SUCCESS (backward compatible)",
         104, true, BT::NodeStatus::SUCCESS, true, "轻放完成"},
    };

    for (auto& c : cases) {
        BT::Blackboard::Ptr bb = BT::Blackboard::create();
        std::string xml = std::string("<root main_tree_to_execute='M'><BehaviorTree ID='M'>") +
            "<BridgePlaceAt sim_mode='false' bridge_host='127.0.0.1' bridge_port='19094' use_xy='false' u='" +
            std::to_string(c.u) + "' v='400' timeout_ms='5000' require_place_verified='" + (c.req ? "true" : "false") +
            "' place_verified='{pv}' arm_msg='{am}' place_ok='{pok}'/></BehaviorTree></root>";
        auto tree = f.createTreeFromText(xml, bb);
        BT::NodeStatus st = BT::NodeStatus::RUNNING;
        for (int i = 0; i < 100 && st == BT::NodeStatus::RUNNING; ++i) {
            st = tree.tickRoot();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        bool pv = true, pok = true;
        std::string am;
        try { pv = bb->get<bool>("pv"); } catch (...) {}
        try { pok = bb->get<bool>("pok"); } catch (...) {}
        try { am = bb->get<std::string>("am"); } catch (...) {}
        bool ok = (st == c.want) && (pv == c.want_pv_out) && (am.find(c.msg_sub) != std::string::npos);
        if (c.req && c.u == 101) ok = ok && !pok;
        if (c.u == 101 && !c.req) ok = ok && pok;  // legacy place_ok stays true unless require_place_verified opted in
        ck(c.name, ok, std::string("st=") + std::string(BT::toStr(st)) + " pv=" + (pv ? "1" : "0") + " pok=" + (pok ? "1" : "0") + " msg=" + am);
    }
    int np = 0;
    for (auto& r : g) if (r.ok) ++np;
    std::printf("PLACE_VERIFIED_PORT_SUMMARY: %d/%d %s\n", np, (int)g.size(), np == (int)g.size() ? "PASS" : "FAIL");
    std::fflush(stdout);
    return np == (int)g.size() ? 0 : 1;
}
