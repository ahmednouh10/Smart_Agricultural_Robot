#include "greenhouse_bt/executor_setup.hpp"

#include <cmath>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace greenhouse_bt
{

namespace
{
template<class T>
T param(rclcpp::Node & n, const std::string & name, const T & def)
{
  return n.declare_parameter<T>(name, def);
}
}  // namespace

ExecutorParams declareAndLoadParams(rclcpp::Node & n)
{
  ExecutorParams e;
  BtParams & b = e.bt;
  b.band_height_m = param(n, "band_height_m", b.band_height_m);                 // student decision 7: 5 cm
  b.cut_timeout_ms = param(n, "cut_timeout_ms", b.cut_timeout_ms);              // student 2026-12-22: 60 s (was 15 s)
  b.look_timeout_ms = param(n, "look_timeout_ms", b.look_timeout_ms);            // camera mode: longer hang guard (RULES a5_camera_real amendment 22)
  b.refine_timeout_s = param(n, "refine_timeout_s", b.refine_timeout_s);         // camera mode: longer hang guard (RULES a5_camera amendment 1)
  b.ack_before_drive = param(n, "ack_before_drive", b.ack_before_drive);        // student decision 9: before EVERY DriveSegment
  b.spray_enabled = param(n, "spray_enabled", b.spray_enabled);                 // Q1: sprayer = disabled stubs
  b.sim_safety_bypass = param(n, "sim_safety_bypass", b.sim_safety_bypass);     // DIAGNOSTIC, sim launch only (student 2026-12-06)
  b.z_start = param(n, "z_start", b.z_start);
  b.z_max = param(n, "z_max", b.z_max);
  b.safe_x = param(n, "safe_pose.x", b.safe_x);
  b.safe_y = param(n, "safe_pose.y", b.safe_y);
  b.tcp_z_at_lift0 = param(n, "tcp_z_at_lift0", b.tcp_z_at_lift0);
  b.cut_pitch_rad = param(n, "cut_pitch_rad", b.cut_pitch_rad);
  b.precut_standoff_m = param(n, "precut_standoff_m", b.precut_standoff_m);
  b.transit_prefetch = param(n, "transit_prefetch", b.transit_prefetch);   // CANDIDATE, RULES A5-P3 amendment 6
  b.mode_command_topic = param(n, "mode_command_topic", b.mode_command_topic);
  b.octomap_links = param(n, "octomap_links", b.octomap_links);
  b.arm_joint_names = param(n, "arm_joint_names", b.arm_joint_names);
  b.stow_joints = param(n, "stow_joints", b.stow_joints);
  b.server_wait_ms = param(n, "server_wait_ms", b.server_wait_ms);
  b.battery_min_v = param(n, "battery_min_v", b.battery_min_v);                // ASSUMED until the battery datasheet is known
  b.shear_empty_close_s = param(n, "shear_empty_close_s", b.shear_empty_close_s);
  b.battery_low_s = param(n, "battery_low_s", b.battery_low_s);
  b.servo_required = param(n, "servo_required", b.servo_required);
  e.tree_file = param(n, "tree_file", e.tree_file);
  e.main_tree = param(n, "main_tree", e.main_tree);
  e.tick_hz = param(n, "tick_hz", e.tick_hz);
  e.n_stations = param(n, "n_stations", e.n_stations);
  e.station_spacing = param(n, "station_spacing", e.station_spacing);
  e.needs_homing_at_start = param(n, "needs_homing_at_start", e.needs_homing_at_start);
  e.groot_enable = param(n, "groot_enable", e.groot_enable);
  e.groot_port = param(n, "groot_port", e.groot_port);
  e.groot_bind = param(n, "groot_bind", e.groot_bind);
  e.event_log_dir = param(n, "event_log_dir", e.event_log_dir);
  e.write_nodes_model = param(n, "write_nodes_model", e.write_nodes_model);
  e.startup_wait_s = param(n, "startup_wait_s", e.startup_wait_s);
  return e;
}

bool firstInputsReady(const BtContext & ctx, std::string & missing)
{
  greenhouse_interfaces::msg::SafetyStatus s;
  sensor_msgs::msg::JointState j;
  double age = 0.0;
  missing.clear();
  if (!ctx.safety.get(s, age)) {missing += "/safety/status ";}
  if (!ctx.joints.get(j, age)) {missing += "/joint_states ";}
  return missing.empty();
}

int levelCount(const BtParams & p)
{
  return static_cast<int>(std::floor((p.z_max - p.z_start) / p.band_height_m + 1e-9)) + 1;
}

void setGlobals(const BT::Blackboard::Ptr & bb, const ExecutorParams & p)
{
  bb->set<bool>("needs_homing", p.needs_homing_at_start);
  bb->set<int>("station_index", 0);
  bb->set<int>("n_stations", p.n_stations);
  bb->set<int>("n_levels", levelCount(p.bt));
  bb->set<double>("station_spacing", p.station_spacing);
  bb->set<unsigned int>("cut_timeout_ms", static_cast<unsigned int>(p.bt.cut_timeout_ms));   // BT Timeout port type is unsigned
  bb->set<bool>("ack_before_drive", p.bt.ack_before_drive);
  bb->set<bool>("spray_enabled", p.bt.spray_enabled);
  bb->set<std::string>("fault_reason", "");
}

std::string installedTreePath(const std::string & file)
{
  return ament_index_cpp::get_package_share_directory("greenhouse_bt") + "/trees/" + file;
}

}  // namespace greenhouse_bt
