// Parameters -> BtParams, and the global (root blackboard) keys of main_tree.xml. Shared by bt_executor and the tests.
#pragma once
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "greenhouse_bt/bt_context.hpp"

namespace greenhouse_bt
{

struct ExecutorParams
{
  BtParams bt;
  std::string tree_file;             // empty = installed trees/main_tree.xml
  std::string main_tree = "Brain";
  double tick_hz = 50.0;
  int n_stations = 3;                // simulation areas: 3 (tomato_aisle.yaml)
  double station_spacing = 1.8;      // m
  bool needs_homing_at_start = false;
  bool groot_enable = true;
  int groot_port = 1667;
  std::string groot_bind = "127.0.0.1";   // no authentication on that port: local only (SSH tunnel for remote use)
  std::string event_log_dir = "";    // empty = ~/.ros/greenhouse_bt
  std::string write_nodes_model;     // non-empty: write the Groot2 node model to this path and exit
};

// declares every parameter on the node (with the defaults above) and reads it back
ExecutorParams declareAndLoadParams(rclcpp::Node & node);

int levelCount(const BtParams & p);   // floor((z_max - z_start) / band_height_m + 1e-9) + 1

// Writes the global keys {@key} before the first tick (the XML holds no values).
void setGlobals(const BT::Blackboard::Ptr & bb, const ExecutorParams & p);

std::string installedTreePath(const std::string & file = "main_tree.xml");

}  // namespace greenhouse_bt
