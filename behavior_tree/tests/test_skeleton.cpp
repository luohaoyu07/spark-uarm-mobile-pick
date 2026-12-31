#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/control_node.h>
#include <behaviortree_cpp_v3/decorator_node.h>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

void printTree(BT::TreeNode* n, int depth) {
    if (!n) return;
    std::string st;
    switch (n->status()) {
        case BT::NodeStatus::SUCCESS: st = "SUCCESS"; break;
        case BT::NodeStatus::FAILURE: st = "FAILURE"; break;
        case BT::NodeStatus::RUNNING: st = "RUNNING"; break;
        default: st = "IDLE"; break;
    }
    std::cout << std::string(depth * 2, ' ') << n->registrationName() << "(" << n->name() << ")=" << st << "\n";
    if (auto cn = dynamic_cast<BT::ControlNode*>(n)) {
        for (auto* ch : cn->children()) printTree(ch, depth + 1);
    } else if (auto dn = dynamic_cast<BT::DecoratorNode*>(n)) {
        if (dn->child()) printTree(dn->child(), depth + 1);
    }
}

int main(int argc, char** argv) {
    std::string dir = argv[1], xml_path = argv[2];
    BT::BehaviorTreeFactory f;
    f.registerFromPlugin(dir + "/libpick_safety_bt.so");
    f.registerFromPlugin(dir + "/libarm_bridge_bt.so");
    auto bb = BT::Blackboard::create();
    auto tree = f.createTreeFromFile(xml_path, bb);
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 15; ++i) {
        auto st = tree.tickRoot();
        int ms = (int)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        std::cout << "=== TICK " << i << " t=" << ms << "ms root_status=" << (int)st << " ===\n";
        printTree(tree.rootNode(), 1);
        std::cout.flush();
        if (st == BT::NodeStatus::SUCCESS || st == BT::NodeStatus::FAILURE) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    std::_Exit(0);
}
