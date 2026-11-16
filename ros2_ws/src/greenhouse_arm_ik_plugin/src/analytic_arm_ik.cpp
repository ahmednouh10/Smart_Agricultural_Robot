// M2b.2: exact closed-form IK of the greenhouse arm as a MoveIt kinematics plugin (port of ros2_ws/tools/arm_ik.py).
//
// Task coordinates: TCP position (x, y, z) in the group base frame and the tool pitch theta, read from the requested
// orientation as the elevation of the TCP z-axis (blade direction): theta = atan2(-a_z, |a_xy|), + = nose down.
// The requested heading and roll are ignored: on this 4-axis arm the heading follows from the position (q1 + q2 + offset).
//
// Closed form (same as arm_ik.py): q4 = theta; the TCP offset from the elbow axis v(theta) = p_w + R_w Ry(theta) p_t is then
// fixed, z gives the lift, and (x, y) is a planar 2R problem with two branches. All geometry comes from the robot model.
#include <cmath>
#include <algorithm>
#include <Eigen/Geometry>
#include <moveit/kinematics_base/kinematics_base.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model/revolute_joint_model.h>
#include <moveit/robot_model/prismatic_joint_model.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace greenhouse_arm
{
static const rclcpp::Logger LOGGER = rclcpp::get_logger("greenhouse_arm.analytic_ik");

class AnalyticArmIK : public kinematics::KinematicsBase
{
public:
  bool initialize(const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModel& robot_model,
                  const std::string& group_name, const std::string& base_frame,
                  const std::vector<std::string>& tip_frames, double search_discretization) override
  {
    node_ = node;
    storeValues(robot_model, group_name, base_frame, tip_frames, search_discretization);
    const auto* jmg = robot_model.getJointModelGroup(group_name);
    if (!jmg) { RCLCPP_ERROR(LOGGER, "group '%s' not found", group_name.c_str()); return false; }
    const auto& jms = jmg->getActiveJointModels();
    if (jms.size() != 4) { RCLCPP_ERROR(LOGGER, "expected 4 active joints, got %zu", jms.size()); return false; }
    for (const auto* jm : jms) {
      joint_names_.push_back(jm->getName());
      const auto& b = jm->getVariableBounds()[0];
      lo_.push_back(b.min_position_); hi_.push_back(b.max_position_);
    }
    link_names_ = tip_frames;
    // joint origins (parent link -> joint frame at q = 0)
    const Eigen::Isometry3d T_lift = jms[0]->getChildLinkModel()->getJointOriginTransform();
    const Eigen::Isometry3d T_sh = jms[1]->getChildLinkModel()->getJointOriginTransform();
    const Eigen::Isometry3d T_el = jms[2]->getChildLinkModel()->getJointOriginTransform();
    const Eigen::Isometry3d T_w = jms[3]->getChildLinkModel()->getJointOriginTransform();
    const auto* tcp = robot_model.getLinkModel(tip_frames.at(0));
    if (!tcp || tcp->getParentLinkModel() != jms[3]->getChildLinkModel()) {
      RCLCPP_ERROR(LOGGER, "tip '%s' must be fixed to the wrist pitch link", tip_frames.at(0).c_str()); return false;
    }
    T_tcp_ = tcp->getJointOriginTransform();
    // the closed form assumes these axes and zero mounting rotations (true for the CAD export); fail loudly otherwise
    auto axis = [](const moveit::core::JointModel* jm) -> Eigen::Vector3d {
      if (auto* r = dynamic_cast<const moveit::core::RevoluteJointModel*>(jm)) return r->getAxis();
      if (auto* p = dynamic_cast<const moveit::core::PrismaticJointModel*>(jm)) return p->getAxis();
      return Eigen::Vector3d::Zero();
    };
    for (int k = 0; k < 3; ++k) {
      if (!axis(jms[k]).isApprox(Eigen::Vector3d::UnitZ(), 1e-9) ||
          !jms[k]->getChildLinkModel()->getJointOriginTransform().linear().isApprox(Eigen::Matrix3d::Identity(), 1e-9)) {
        RCLCPP_ERROR(LOGGER, "joint %s: axis must be +z and origin rotation identity", jms[k]->getName().c_str()); return false;
      }
    }
    if (!axis(jms[3]).isApprox(Eigen::Vector3d::UnitY(), 1e-9)) { RCLCPP_ERROR(LOGGER, "wrist pitch axis must be +y"); return false; }
    if (robot_model.getLinkModel(base_frame) != jms[0]->getParentLinkModel()) {
      RCLCPP_ERROR(LOGGER, "base frame '%s' must be the parent of the lift joint", base_frame.c_str()); return false;
    }
    p_lift_ = T_lift.translation(); p_sh_ = T_sh.translation(); p_el_ = T_el.translation();
    p_w_ = T_w.translation(); R_w_ = T_w.linear(); p_t_ = T_tcp_.translation();
    a_ = std::hypot(p_el_.x(), p_el_.y()); alpha_ = std::atan2(p_el_.y(), p_el_.x());
    sh_xy_ = (p_lift_ + p_sh_).head<2>(); z0_ = p_lift_.z() + p_sh_.z() + p_el_.z();
    RCLCPP_INFO(LOGGER, "analytic 4-DOF IK ready: a=%.6f m, shoulder xy=(%.6f, %.6f). Only position and tool pitch are "
                "solved: the requested heading and roll are ignored (the heading follows from the position on this arm).",
                a_, sh_xy_.x(), sh_xy_.y());
    return true;
  }

  bool getPositionIK(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed, std::vector<double>& sol,
                     moveit_msgs::msg::MoveItErrorCodes& ec, const kinematics::KinematicsQueryOptions& = {}) const override
  {
    return search(pose, seed, nullptr, sol, IKCallbackFn(), ec);
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed, double,
                        std::vector<double>& sol, moveit_msgs::msg::MoveItErrorCodes& ec,
                        const kinematics::KinematicsQueryOptions& = {}) const override
  {
    return search(pose, seed, nullptr, sol, IKCallbackFn(), ec);
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed, double,
                        const std::vector<double>& cl, std::vector<double>& sol, moveit_msgs::msg::MoveItErrorCodes& ec,
                        const kinematics::KinematicsQueryOptions& = {}) const override
  {
    return search(pose, seed, &cl, sol, IKCallbackFn(), ec);
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed, double,
                        std::vector<double>& sol, const IKCallbackFn& cb, moveit_msgs::msg::MoveItErrorCodes& ec,
                        const kinematics::KinematicsQueryOptions& = {}) const override
  {
    return search(pose, seed, nullptr, sol, cb, ec);
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed, double,
                        const std::vector<double>& cl, std::vector<double>& sol, const IKCallbackFn& cb,
                        moveit_msgs::msg::MoveItErrorCodes& ec, const kinematics::KinematicsQueryOptions& = {}) const override
  {
    return search(pose, seed, &cl, sol, cb, ec);
  }

  bool getPositionFK(const std::vector<std::string>& links, const std::vector<double>& q,
                     std::vector<geometry_msgs::msg::Pose>& poses) const override
  {
    poses.clear();
    for (const auto& l : links) {
      if (l != link_names_.at(0)) return false;
      const Eigen::Isometry3d T = fk(q);
      geometry_msgs::msg::Pose p; p.position.x = T.translation().x(); p.position.y = T.translation().y(); p.position.z = T.translation().z();
      const Eigen::Quaterniond qq(T.linear()); p.orientation.x = qq.x(); p.orientation.y = qq.y(); p.orientation.z = qq.z(); p.orientation.w = qq.w();
      poses.push_back(p);
    }
    return true;
  }
  const std::vector<std::string>& getJointNames() const override { return joint_names_; }
  const std::vector<std::string>& getLinkNames() const override { return link_names_; }

private:
  static Eigen::Matrix3d Ry(double t) { return Eigen::AngleAxisd(t, Eigen::Vector3d::UnitY()).toRotationMatrix(); }
  static Eigen::Matrix3d Rz(double t) { return Eigen::AngleAxisd(t, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }
  static double wrap(double x) { return std::remainder(x, 2.0 * M_PI); }

  Eigen::Isometry3d fk(const std::vector<double>& q) const
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    const Eigen::Matrix3d R1 = Rz(q[1]), R2 = Rz(q[1]) * Rz(q[2]);
    T.translation() = p_lift_ + Eigen::Vector3d(0, 0, q[0]) + p_sh_ + R1 * p_el_ + R2 * (p_w_ + R_w_ * Ry(q[3]) * p_t_);
    T.linear() = R2 * R_w_ * Ry(q[3]) * T_tcp_.linear();
    return T;
  }

  // all solutions (both elbow branches) within the joint limits
  std::vector<std::vector<double>> solveAll(const Eigen::Vector3d& x, double theta) const
  {
    std::vector<std::vector<double>> out;
    const Eigen::Vector3d v = p_w_ + R_w_ * Ry(theta) * p_t_;
    const double b = std::hypot(v.x(), v.y()), beta = std::atan2(v.y(), v.x());
    const double d = x.z() - (z0_ + v.z());
    const Eigen::Vector2d r = x.head<2>() - sh_xy_;
    double c = (r.squaredNorm() - a_ * a_ - b * b) / (2.0 * a_ * b);
    if (std::abs(c) > 1.0 + 1e-12) return out;
    c = std::clamp(c, -1.0, 1.0);
    for (int br : {+1, -1}) {
      const double phi = br * std::acos(c);
      const double q1 = std::atan2(r.y(), r.x()) - std::atan2(b * std::sin(phi), a_ + b * std::cos(phi)) - alpha_;
      const double q2 = phi - beta + alpha_;
      std::vector<double> q = {d, wrap(q1), wrap(q2), theta};
      bool ok = true;
      for (size_t k = 0; k < 4; ++k) ok = ok && q[k] >= lo_[k] - 1e-9 && q[k] <= hi_[k] + 1e-9;
      if (ok) out.push_back(q);
      if (c == 1.0 || c == -1.0) break;                       // single solution at the singularity
    }
    return out;
  }

  bool search(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed, const std::vector<double>* cl,
              std::vector<double>& sol, const IKCallbackFn& cb, moveit_msgs::msg::MoveItErrorCodes& ec) const
  {
    if (seed.size() != joint_names_.size()) {                                   // the branch choice and sorting read seed[0..3]
      RCLCPP_ERROR(LOGGER, "seed has %zu values, expected %zu", seed.size(), joint_names_.size());
      ec.val = ec.INVALID_ROBOT_STATE; return false;
    }
    const Eigen::Vector3d x(pose.position.x, pose.position.y, pose.position.z);
    const Eigen::Quaterniond qo(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const Eigen::Vector3d a = qo.normalized().toRotationMatrix().col(2);          // requested blade direction
    const double theta = std::atan2(-a.z(), std::hypot(a.x(), a.y()));
    auto cands = solveAll(x, theta);
    if (cl && cl->size() == 4) {                                                 // consistency limits around the seed
      cands.erase(std::remove_if(cands.begin(), cands.end(), [&](const std::vector<double>& q) {
        for (size_t k = 0; k < 4; ++k) if (std::abs(q[k] - seed[k]) > (*cl)[k]) return true;
        return false; }), cands.end());
    }
    std::sort(cands.begin(), cands.end(), [&](const std::vector<double>& p, const std::vector<double>& q) {
      double dp = 0, dq = 0;
      for (size_t k = 0; k < 4; ++k) { dp += std::abs(p[k] - seed[k]); dq += std::abs(q[k] - seed[k]); }
      return dp < dq; });
    for (const auto& q : cands) {
      if (cb) {
        moveit_msgs::msg::MoveItErrorCodes e; e.val = e.SUCCESS;
        cb(pose, q, e);
        if (e.val != e.SUCCESS) continue;                                        // e.g. in collision: try the other branch
      }
      sol = q; ec.val = ec.SUCCESS; return true;
    }
    ec.val = ec.NO_IK_SOLUTION; return false;
  }

  rclcpp::Node::SharedPtr node_;
  std::vector<std::string> joint_names_, link_names_;
  std::vector<double> lo_, hi_;
  Eigen::Isometry3d T_tcp_;
  Eigen::Vector3d p_lift_, p_sh_, p_el_, p_w_, p_t_;
  Eigen::Matrix3d R_w_;
  Eigen::Vector2d sh_xy_;
  double a_{0}, alpha_{0}, z0_{0};
};
}  // namespace greenhouse_arm

PLUGINLIB_EXPORT_CLASS(greenhouse_arm::AnalyticArmIK, kinematics::KinematicsBase)
