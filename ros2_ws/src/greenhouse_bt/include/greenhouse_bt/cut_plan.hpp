// CutPlan: the one custom blackboard type (never written as text in the tree XML). The tree holds only the leaf id; this is the
// refined cut point of ONE leaf while it is being cut (set by CloseUpConfirm, refined by RefineTargetAtStandoff).
#pragma once
#include <cmath>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

namespace greenhouse_bt
{

struct CutPlan
{
  std::string leaf_id;
  geometry_msgs::msg::PoseStamped cut_point;   // base_footprint; orientation as /cut_targets (S2)
  double pitch = 0.0;                          // rad, wrist pitch for the approach (see approachDirection / BtParams::cut_pitch_rad)
  int ik_branch = -1;                          // -1 = the arm commander chooses
  bool valid = false;
};

// Unit vector of the TCP approach axis. ASSUMED convention (board B4): tcp +z = approach, so it is the rotated z axis of the cut
// point orientation. One function so the convention is changed in one place when M / S / perception agree.
inline void approachDirection(const geometry_msgs::msg::Quaternion & q, double out[3])
{
  // third column of the rotation matrix
  out[0] = 2.0 * (q.x * q.z + q.w * q.y);
  out[1] = 2.0 * (q.y * q.z - q.w * q.x);
  out[2] = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const double n = std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
  if (n > 1e-9) {for (int i = 0; i < 3; ++i) {out[i] /= n;}} else {out[0] = 1.0; out[1] = 0.0; out[2] = 0.0;}
}

// Point `standoff` metres in front of the cut point (against the approach direction).
inline geometry_msgs::msg::PointStamped preCutPoint(const CutPlan & plan, double standoff)
{
  double a[3];
  approachDirection(plan.cut_point.pose.orientation, a);
  geometry_msgs::msg::PointStamped p;
  p.header = plan.cut_point.header;
  p.point.x = plan.cut_point.pose.position.x - standoff * a[0];
  p.point.y = plan.cut_point.pose.position.y - standoff * a[1];
  p.point.z = plan.cut_point.pose.position.z - standoff * a[2];
  return p;
}

}  // namespace greenhouse_bt
