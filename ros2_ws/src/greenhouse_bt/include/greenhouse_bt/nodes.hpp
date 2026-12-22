// Registration of every custom BT node (nodes_model.xml) and the few helpers tests need.
#pragma once
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "greenhouse_bt/bt_context.hpp"
#include "greenhouse_bt/cut_plan.hpp"

namespace greenhouse_bt
{

// each file registers its own families
void registerBasicNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx);
void registerPerceptionNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx);
void registerArmNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx);
void registerScopedAllowOctomap(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx);

// All of the above. The factory then knows every node of trees/main_tree.xml.
void registerAllNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx);

// Operator prompt text (student decision 8: the ack names the blind homing sweep).
std::string ackPrompt(const std::string & purpose, bool needs_homing, int station_index = 0);

}  // namespace greenhouse_bt
