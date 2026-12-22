// bt_executor: loads trees/main_tree.xml, registers every custom node, ticks at tick_hz on the MAIN thread; two executor threads spin the
// ROS node (callbacks only fill caches). Groot2Publisher on a local port; JSON-lines event log of every node status change.
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/abstract_logger.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "greenhouse_bt/executor_setup.hpp"
#include "greenhouse_bt/nodes.hpp"

namespace
{
// one JSON line per node status change (incl. transitions to IDLE, so halts are visible)
class JsonEventLogger : public BT::StatusChangeLogger
{
public:
  JsonEventLogger(BT::TreeNode * root, const std::string & path, rclcpp::Node::SharedPtr n)
  : BT::StatusChangeLogger(root), out_(path), node_(std::move(n))
  {
    enableTransitionToIdle(true);
    out_ << std::fixed << std::setprecision(6);   // the default (6 digits) loses the milliseconds after 1000 s
  }
  void callback(BT::Duration ts, const BT::TreeNode & node, BT::NodeStatus prev, BT::NodeStatus st) override
  {
    // a condition that ticks every cycle (SystemHealthy) would flood the log: only log it when its status changes
    if (node.type() == BT::NodeType::CONDITION && prev == st) {return;}
    out_ << "{\"t_ros\":" << node_->now().seconds() << ",\"t_bt_ms\":"
         << std::chrono::duration_cast<std::chrono::milliseconds>(ts).count() << ",\"uid\":" << node.UID()
         << ",\"id\":\"" << node.registrationName() << "\",\"name\":\"" << node.name() << "\",\"prev\":\"" << BT::toStr(prev)
         << "\",\"status\":\"" << BT::toStr(st) << "\"}\n";
    out_.flush();   // one line at a time: bt_live_view.py follows this file live (Groot2 free edition monitors <= 20 nodes only)
  }
  void flush() override {out_.flush();}
private:
  std::ofstream out_;
  rclcpp::Node::SharedPtr node_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("bt_executor");
  auto params = greenhouse_bt::declareAndLoadParams(*node);
  auto ctx = std::make_shared<greenhouse_bt::BtContext>(node, params.bt);

  BT::BehaviorTreeFactory factory;
  greenhouse_bt::registerAllNodes(factory, ctx);

  if (!params.write_nodes_model.empty()) {
    std::ofstream(params.write_nodes_model) << BT::writeTreeNodesModelXML(factory);
    RCLCPP_INFO(node->get_logger(), "node model written to %s", params.write_nodes_model.c_str());
    rclcpp::shutdown();
    return 0;
  }

  const std::string file = params.tree_file.empty() ? greenhouse_bt::installedTreePath() : params.tree_file;
  BT::Tree tree;
  try {
    factory.registerBehaviorTreeFromFile(file);
    tree = factory.createTree(params.main_tree);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "cannot load %s: %s", file.c_str(), e.what());
    rclcpp::shutdown();
    return 1;
  }
  greenhouse_bt::setGlobals(tree.rootBlackboard(), params);

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  std::thread spinner([&exec]() {exec.spin();});

  std::unique_ptr<BT::Groot2Publisher> groot;
  if (params.groot_enable) {
    try {
      groot = std::make_unique<BT::Groot2Publisher>(tree, params.groot_port, params.groot_bind);
    } catch (const std::exception & e) {
      RCLCPP_WARN(node->get_logger(), "Groot2Publisher not started: %s", e.what());
    }
  }
  std::string dir = params.event_log_dir.empty() ? std::string(std::getenv("HOME") ? std::getenv("HOME") : ".") + "/.ros/greenhouse_bt" :
    params.event_log_dir;
  std::string mk = "mkdir -p '" + dir + "'";
  if (std::system(mk.c_str()) != 0) {RCLCPP_WARN(node->get_logger(), "cannot create %s", dir.c_str());}
  JsonEventLogger logger(tree.rootNode(), dir + "/bt_events.jsonl", node);
  // the instantiated tree with every node's _uid (= "uid" of bt_events.jsonl), for bt_live_view.py and offline analysis
  std::ofstream(dir + "/bt_tree.xml") << BT::WriteTreeToXML(tree, true, false);

  RCLCPP_INFO(node->get_logger(), "bt_executor: %s, main tree %s, %.0f Hz, band %.3f m (%d bands), cut timeout %d ms",
    file.c_str(), params.main_tree.c_str(), params.tick_hz, params.bt.band_height_m, greenhouse_bt::levelCount(params.bt),
    params.bt.cut_timeout_ms);

  // Phase 3 fix: do not tick before the first inputs arrived (the first tick would fail closed and run SafeStop at start)
  if (params.startup_wait_s > 0.0) {
    const auto t_end = std::chrono::steady_clock::now() + std::chrono::duration<double>(params.startup_wait_s);
    std::string missing;
    while (rclcpp::ok() && !greenhouse_bt::firstInputsReady(*ctx, missing) && std::chrono::steady_clock::now() < t_end) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (missing.empty()) {RCLCPP_INFO(node->get_logger(), "first /safety/status and /joint_states received: ticking");} else {
      RCLCPP_WARN(node->get_logger(), "startup wait %.1f s over, still missing: %s-> ticking anyway (fails closed)",
        params.startup_wait_s, missing.c_str());
    }
  }

  const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(1.0 / params.tick_hz));
  while (rclcpp::ok()) {
    const auto s = tree.tickOnce();
    if (s != BT::NodeStatus::RUNNING) {
      RCLCPP_ERROR(node->get_logger(), "the tree ended with %s", BT::toStr(s).c_str());
      break;
    }
    tree.sleep(period);
  }
  tree.haltTree();
  logger.flush();
  exec.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
