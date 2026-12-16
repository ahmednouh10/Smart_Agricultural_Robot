// Publishes the positions of the plant joints (soft leaves, stalks) of the realistic scene, so that the simulated camera
// draws a pushed leaf where the physics has it. Measurement only: it never writes to the simulation. Plugin of
// mujoco_ros2_control's node, loaded by mission_sim.launch.py when the scene has soft leaves.
// Parameters: prefixes (joint name starts), topic ("/soft_joint_states"), publish_rate (10 Hz).
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace greenhouse_mujoco_plugins
{
class SoftJointPublisher : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
  using JointState = sensor_msgs::msg::JointState;

public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel * m, mjData *) override
  {
    node_ = node; const std::string p = "mujoco_plugins." + node->get_sub_namespace() + ".";
    auto par = [&](const std::string & n, auto def) {if (!node->has_parameter(p + n)) {node->declare_parameter(p + n, def);} return node->get_parameter(p + n).get_value<decltype(def)>();};
    const auto prefixes = par("prefixes", std::vector<std::string>{"soft_"}); const auto topic = par("topic", std::string("/soft_joint_states")); const double rate = par("publish_rate", 10.0);
    if (rate <= 0.0) {RCLCPP_ERROR(node->get_logger(), "soft_joint_publisher: publish_rate must be > 0"); return false;}
    for (int j = 0; j < m->njnt; ++j) {
      if (m->jnt_type[j] != mjJNT_HINGE && m->jnt_type[j] != mjJNT_SLIDE) {continue;}
      const char * c = mj_id2name(m, mjOBJ_JOINT, j); const std::string name = c ? c : "";
      for (const auto & q : prefixes) {if (!q.empty() && name.rfind(q, 0) == 0) {msg_.name.push_back(name); adr_.push_back(m->jnt_qposadr[j]); break;}}
    }
    msg_.position.assign(adr_.size(), 0.0); period_ = rclcpp::Duration::from_seconds(1.0 / rate); last_ = node->get_clock()->now();
    raw_ = node->create_publisher<JointState>(topic, rclcpp::SystemDefaultsQoS()); pub_ = std::make_unique<realtime_tools::RealtimePublisher<JointState>>(raw_);
    RCLCPP_INFO(node->get_logger(), "soft_joint_publisher: %zu plant joints on %s at %.1f Hz", adr_.size(), topic.c_str(), rate); return true;
  }

  void update_write(const mjModel *, mjData * d) override
  {
    const auto now = node_->get_clock()->now(); if (now - last_ < period_) {return;}
    last_ = now; msg_.header.stamp = now; for (size_t i = 0; i < adr_.size(); ++i) {msg_.position[i] = d->qpos[adr_[i]];}
    if (pub_->trylock()) {pub_->msg_ = msg_; pub_->unlockAndPublish();}
  }

  void cleanup() override {pub_.reset(); raw_.reset(); node_.reset();}

private:
  rclcpp::Node::SharedPtr node_; std::vector<int> adr_; JointState msg_; rclcpp::Publisher<JointState>::SharedPtr raw_;
  std::unique_ptr<realtime_tools::RealtimePublisher<JointState>> pub_; rclcpp::Duration period_{0, 0}; rclcpp::Time last_{0, 0, RCL_ROS_TIME};
};
}  // namespace greenhouse_mujoco_plugins

PLUGINLIB_EXPORT_CLASS(greenhouse_mujoco_plugins::SoftJointPublisher, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
