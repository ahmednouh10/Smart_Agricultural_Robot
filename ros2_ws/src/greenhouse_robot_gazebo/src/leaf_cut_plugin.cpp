// LeafCutPlugin (world plugin)
// ----------------------------
// Makes the infected leaves cuttable by the shear. Each infected leaf is its own small model ("infected_leaf_N"), held to
// the plant by a fixed joint ("stalk"); its stalk is a thin cylinder collision named "stalk".
// Every physics step this plugin reads the contacts on all leaf stalks from Gazebo's contact manager. When BOTH shear jaws
// press on one stalk with at least <cut_force> newtons each, for <hold_steps> steps in a row, that leaf's stalk joint is
// detached: the leaf falls. Each cut is published once on /leaf_cut (std_msgs/String: "<leaf> F_left=.. F_right=..").
//
// Gazebo is a rigid-body simulator: it cannot simulate the stalk material failing. The cut force is therefore an INPUT
// (measure it by cutting real tomato leaf stalks); this plugin checks that the shear applies it from both sides.
//
// SDF (inside <world>):
//   <plugin name="leaf_cut" filename="libleaf_cut_plugin.so">
//     <cut_force>20</cut_force> <hold_steps>20</hold_steps> <model_prefix>infected_leaf_</model_prefix>
//     <left_jaw>left_blade_link</left_jaw> <right_jaw>right_blade_link</right_jaw>
//   </plugin>
#include <map>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace greenhouse_robot_gazebo
{
class LeafCutPlugin : public gazebo::WorldPlugin
{
public:
  void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    cut_force_ = sdf->Get<double>("cut_force", 20.0).first;
    hold_steps_ = sdf->Get<int>("hold_steps", 20).first;
    prefix_ = sdf->Get<std::string>("model_prefix", "infected_leaf_").first;
    left_ = sdf->Get<std::string>("left_jaw", "left_blade_link").first;
    right_ = sdf->Get<std::string>("right_jaw", "right_blade_link").first;
    node_ = gazebo_ros::Node::Get(sdf);
    pub_ = node_->create_publisher<std_msgs::msg::String>("/leaf_cut", 10);
    conn_ = gazebo::event::Events::ConnectWorldUpdateEnd(std::bind(&LeafCutPlugin::OnUpdate, this));
  }

private:
  // The contact manager stores contacts only for collisions that something listens to: register the leaf stalks.
  void RegisterFilter()
  {
    std::vector<std::string> stalks;
    for (const auto & m : world_->Models()) {
      if (m->GetName().rfind(prefix_, 0) != 0) {continue;}
      for (const auto & l : m->GetLinks()) {
        for (const auto & c : l->GetCollisions()) {stalks.push_back(c->GetScopedName());}
      }
    }
    if (!stalks.empty()) {
      world_->Physics()->GetContactManager()->CreateFilter("leaf_cut_stalks", stalks);
      RCLCPP_INFO(node_->get_logger(), "leaf cut: watching %zu leaf stalks, cut force %.1f N per jaw",
        stalks.size(), cut_force_);
      registered_ = true;
    }
  }

  void OnUpdate()
  {
    if (!registered_) {RegisterFilter(); return;}
    auto mgr = world_->Physics()->GetContactManager();
    std::map<std::string, std::pair<double, double>> force;          // leaf model -> (left jaw, right jaw) [N]
    const unsigned int n = mgr->GetContactCount();
    const auto & contacts = mgr->GetContacts();
    for (unsigned int i = 0; i < n && i < contacts.size(); ++i) {
      const auto * c = contacts[i];
      if (!c || !c->collision1 || !c->collision2) {continue;}
      const std::string a = c->collision1->GetScopedName(), b = c->collision2->GetScopedName();
      const bool leaf_is_a = a.rfind(prefix_, 0) == 0;
      const std::string & leaf = leaf_is_a ? a : b;
      const std::string & other = leaf_is_a ? b : a;
      if (leaf.rfind(prefix_, 0) != 0) {continue;}
      const bool is_left = other.find(left_) != std::string::npos;
      const bool is_right = other.find(right_) != std::string::npos;
      if (!is_left && !is_right) {continue;}
      double f = 0.0;
      for (int k = 0; k < c->count; ++k) {
        f += (leaf_is_a ? c->wrench[k].body1Force : c->wrench[k].body2Force).Length();
      }
      auto & lr = force[leaf.substr(0, leaf.find("::"))];
      (is_left ? lr.first : lr.second) += f;
    }
    for (auto it = watch_.begin(); it != watch_.end();) {              // log how far a cut leaf has dropped
      auto m = world_->ModelByName(it->first);
      if (m && it->second.second == 120) {                             // stalk segment cleared: collide again (bed, soil)
        for (const auto & l : m->GetLinks()) {for (const auto & c : l->GetCollisions()) {c->SetCollideBits(0xffff); c->SetCategoryBits(0xffff);}}
      }
      if (m && ++it->second.second % 500 == 0) {
        RCLCPP_INFO(node_->get_logger(), "leaf cut: %s dropped %.3f m after %.1f s", it->first.c_str(),
          it->second.first - m->WorldPose().Pos().Z(), it->second.second * 0.001);
      }
      if (!m || it->second.second >= 3000) {it = watch_.erase(it);} else {++it;}
    }
    for (auto & kv : steps_) {                                         // reset leaves no longer squeezed
      auto it = force.find(kv.first);
      if (it == force.end() || it->second.first < cut_force_ || it->second.second < cut_force_) {kv.second = 0;}
    }
    ++step_;
    for (const auto & kv : force) {
      if (cut_.count(kv.first)) {continue;}
      peak_[kv.first] = std::max(peak_[kv.first], std::min(kv.second.first, kv.second.second));
      if (step_ % 250 == 0) {                                          // diagnostics: jaw forces on a touched stalk
        RCLCPP_INFO(node_->get_logger(), "leaf contact: %s F_left=%.1f F_right=%.1f N", kv.first.c_str(),
          kv.second.first, kv.second.second);
      }
      if (kv.second.first < cut_force_ || kv.second.second < cut_force_) {continue;}
      if (++steps_[kv.first] < hold_steps_) {continue;}
      auto model = world_->ModelByName(kv.first);
      int n_joints = 0;
      if (model) {
        for (const auto & j : model->GetJoints()) {++n_joints; j->Detach();}   // the stalk (fixed joint to the world)
        while (!model->GetJoints().empty()) {model->RemoveJoint(model->GetJoints().front()->GetName());}
        model->SetAutoDisable(false);                                  // a body held still is put to sleep by ODE:
        for (const auto & l : model->GetLinks()) {l->SetEnabled(true); l->SetGravityMode(true);}   // wake it so it falls
        {watch_[kv.first] = {model->WorldPose().Pos().Z(), 0};
        // A real cut splits the stalk: the piece between the jaws stays on the plant. Here the whole stalk belongs to
        // the leaf, so let it pass through everything for 0.12 s (it falls about 7 cm, clear of the jaws), then land.
        for (const auto & l : model->GetLinks()) {for (const auto & c : l->GetCollisions()) {c->SetCollideBits(0x0); c->SetCategoryBits(0x0);}}
      }
      }
      RCLCPP_INFO(node_->get_logger(), "leaf cut: %s detached %d joint(s)", kv.first.c_str(), n_joints);
      cut_.insert({kv.first, true});
      std_msgs::msg::String msg;
      msg.data = kv.first + " F_left=" + std::to_string(kv.second.first) + " F_right=" + std::to_string(kv.second.second);
      pub_->publish(msg);
      RCLCPP_INFO(node_->get_logger(), "leaf cut: %s", msg.data.c_str());
    }
  }

  gazebo::physics::WorldPtr world_;
  gazebo::event::ConnectionPtr conn_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  std::string prefix_, left_, right_;
  double cut_force_{20.0};
  int hold_steps_{20};
  long step_{0};
  bool registered_{false};
  std::map<std::string, int> steps_;
  std::map<std::string, double> peak_;
  std::map<std::string, bool> cut_;
  std::map<std::string, std::pair<double, int>> watch_;               // leaf -> (height at the cut, steps since)
};
GZ_REGISTER_WORLD_PLUGIN(LeafCutPlugin)
}  // namespace greenhouse_robot_gazebo
