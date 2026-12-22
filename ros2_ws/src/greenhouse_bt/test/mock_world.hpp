// Mock servers + publishers for the in-process tests (pass criteria: docs/rnd/2026-12-05/PHASE2_TESTS_B.md).
// One MockWorld node (own multi-threaded executor) plays: MoveArm server (M), FollowJointTrajectory server (JTC), AlignAtStandoff (S),
// GripperCommand, DriveSegment, InspectWindow, perception gateway services, pause_servo, clear_octomap, get/apply_planning_scene,
// and publishes /safety/status, /joint_states, /odom. Everything is ordered by one global sequence counter (log()).
#pragma once
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "greenhouse_bt/acm_utils.hpp"
#include "greenhouse_bt/bt_context.hpp"
#include "greenhouse_bt/nodes.hpp"
#include "greenhouse_interfaces/action/align_at_standoff.hpp"
#include "greenhouse_interfaces/action/drive_segment.hpp"
#include "greenhouse_interfaces/action/inspect_window.hpp"
#include "greenhouse_interfaces/action/move_arm.hpp"
#include "greenhouse_interfaces/srv/blacklist.hpp"
#include "greenhouse_interfaces/srv/get_look_pose.hpp"
#include "greenhouse_interfaces/srv/next_target.hpp"
#include "greenhouse_interfaces/srv/refine_cut_point.hpp"
#include "greenhouse_interfaces/srv/requeue_blacklisted.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/empty.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace gbt_test
{
namespace gi = greenhouse_interfaces;
using Clock = std::chrono::steady_clock;

inline double msSince(Clock::time_point t) {return std::chrono::duration<double, std::milli>(Clock::now() - t).count();}

template<class Pred>
bool waitFor(Pred p, double timeout_s = 3.0, int poll_ms = 2)
{
  const auto t0 = Clock::now();
  while (std::chrono::duration<double>(Clock::now() - t0).count() < timeout_s) {
    if (p()) {return true;}
    std::this_thread::sleep_for(std::chrono::milliseconds(poll_ms));
  }
  return p();
}

// ------------------------------------------------------------------------------------------------ generic mocked action server
// mode: SUCCEED (after delay_ms), HOLD (until cancelled), ABORT (at once), IGNORE_CANCEL (holds, refuses cancel), REJECT
enum class Mode { SUCCEED, HOLD, ABORT, IGNORE_CANCEL, REJECT };

template<class A>
class MockAction
{
public:
  using GH = rclcpp_action::ServerGoalHandle<A>;
  using Goal = typename A::Goal;
  using Result = typename A::Result;

  MockAction(
    rclcpp::Node::SharedPtr node, const std::string & name, std::function<void(const std::string &)> log)
  : log_(std::move(log)), name_(name)
  {
    // One request at a time, as in the real servers. Humble's C++ server answers "accepted" before it has stored the goal: in a reentrant group a second
    // thread could take the client's result request in between and answer "goal unknown" (status 0). Same load, 2026-12-22: 14 of 14 test runs hit it with a reentrant group, 0 of 14 with this one.
    cbg_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    server_ = rclcpp_action::create_server<A>(
      node, name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Goal> g) {
        std::this_thread::sleep_for(std::chrono::milliseconds(accept_delay_ms.load()));
        {
          std::lock_guard<std::mutex> lk(m);
          goals.push_back(*g);
        }
        ++n_goals;
        log_(name_ + ":goal");
        return mode.load() == Mode::REJECT ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<GH>) {
        ++n_cancels;
        log_(name_ + ":cancel");
        return mode.load() == Mode::IGNORE_CANCEL ? rclcpp_action::CancelResponse::REJECT : rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GH> gh) {
        std::lock_guard<std::mutex> lk(m);
        threads.emplace_back([this, gh]() {run(gh);});
      },
      rcl_action_server_get_default_options(), cbg_);
  }
  ~MockAction()
  {
    stop = true;
    for (auto & t : threads) {if (t.joinable()) {t.join();}}
  }

  std::mutex m;
  std::vector<Goal> goals;
  std::atomic<int> n_goals{0}, n_cancels{0};
  std::atomic<Mode> mode{Mode::SUCCEED};
  std::atomic<int> delay_ms{20};
  std::atomic<int> accept_delay_ms{0};
  std::atomic<bool> release{false};      // lets IGNORE_CANCEL / HOLD goals finish with success
  std::function<void(const Goal &, Result &)> fill = [](const Goal &, Result &) {};   // result content for SUCCEED
  std::function<void(Result &)> fill_abort = [](Result &) {};
  std::atomic<int> n_done{0};

private:
  void run(std::shared_ptr<GH> gh)
  {
    auto res = std::make_shared<Result>();
    const auto t0 = Clock::now();
    const Mode md = mode.load();
    while (!stop) {
      if (gh->is_canceling() && md != Mode::IGNORE_CANCEL) {
        gh->canceled(res);
        ++n_done;
        return;
      }
      if (md == Mode::ABORT) {fill_abort(*res); gh->abort(res); ++n_done; return;}
      if (md == Mode::SUCCEED && msSince(t0) >= delay_ms.load()) {
        fill(*gh->get_goal(), *res);
        gh->succeed(res);
        ++n_done;
        return;
      }
      if ((md == Mode::HOLD || md == Mode::IGNORE_CANCEL) && release.load()) {
        fill(*gh->get_goal(), *res);
        gh->succeed(res);
        ++n_done;
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
  std::function<void(const std::string &)> log_;
  std::string name_;
  rclcpp::CallbackGroup::SharedPtr cbg_;
  typename rclcpp_action::Server<A>::SharedPtr server_;
  std::vector<std::thread> threads;
  std::atomic<bool> stop{false};
};

// ------------------------------------------------------------------------------------------------ generic mocked service
template<class S>
class MockService
{
public:
  using Req = typename S::Request;
  using Resp = typename S::Response;
  MockService(
    rclcpp::Node::SharedPtr node, const std::string & name, rclcpp::CallbackGroup::SharedPtr cbg, std::function<void(const std::string &)> log)
  : node_(node), name_(name), cbg_(cbg), log_(std::move(log))
  {
    enable();
  }
  void enable()
  {
    svc_ = node_->create_service<S>(
      name_, [this](const std::shared_ptr<Req> req, std::shared_ptr<Resp> resp) {
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms.load()));
        ++calls;
        log_(name_ + ":call");
        if (handler) {handler(*req, *resp);}
      }, rmw_qos_profile_services_default, cbg_);
  }
  void disable() {svc_.reset();}
  std::function<void(const Req &, Resp &)> handler;
  std::atomic<int> calls{0};
  std::atomic<int> delay_ms{0};
private:
  rclcpp::Node::SharedPtr node_;
  std::string name_;
  rclcpp::CallbackGroup::SharedPtr cbg_;
  std::function<void(const std::string &)> log_;
  typename rclcpp::Service<S>::SharedPtr svc_;
};

// ------------------------------------------------------------------------------------------------ the world
class MockWorld
{
public:
  using Fjt = control_msgs::action::FollowJointTrajectory;
  using Gripper = control_msgs::action::GripperCommand;
  using Apply = moveit_msgs::srv::ApplyPlanningScene;
  using Get = moveit_msgs::srv::GetPlanningScene;
  using Acm_t = moveit_msgs::msg::AllowedCollisionMatrix;

  MockWorld()
  {
    static std::atomic<int> counter{0};
    node = std::make_shared<rclcpp::Node>("mock_world_" + std::to_string(counter++));
    cbg = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    auto lg = [this](const std::string & s) {log(s);};
    move_arm = std::make_unique<MockAction<gi::action::MoveArm>>(node, "/arm_commander/move_arm", lg);
    fjt = std::make_unique<MockAction<Fjt>>(node, "/arm_controller/follow_joint_trajectory", lg);
    align = std::make_unique<MockAction<gi::action::AlignAtStandoff>>(node, "/standoff_aligner/align", lg);
    gripper = std::make_unique<MockAction<Gripper>>(node, "/blade_controller/gripper_cmd", lg);
    drive = std::make_unique<MockAction<gi::action::DriveSegment>>(node, "/row_drive/drive_segment", lg);
    inspect = std::make_unique<MockAction<gi::action::InspectWindow>>(node, "/perception/inspect_window", lg);
    pause = std::make_unique<MockService<std_srvs::srv::Trigger>>(node, "/servo_node/pause_servo", cbg, lg);
    next_target = std::make_unique<MockService<gi::srv::NextTarget>>(node, "/perception/next_target", cbg, lg);
    blacklist = std::make_unique<MockService<gi::srv::Blacklist>>(node, "/perception/blacklist", cbg, lg);
    requeue = std::make_unique<MockService<gi::srv::RequeueBlacklisted>>(node, "/perception/requeue_blacklisted", cbg, lg);
    look_pose = std::make_unique<MockService<gi::srv::GetLookPose>>(node, "/perception/get_look_pose", cbg, lg);
    refine = std::make_unique<MockService<gi::srv::RefineCutPoint>>(node, "/perception/refine_cut_point", cbg, lg);
    perception_ready = std::make_unique<MockService<std_srvs::srv::Trigger>>(node, "/perception/ready", cbg, lg);
    clear_octomap = std::make_unique<MockService<std_srvs::srv::Empty>>(node, "/clear_octomap", cbg, lg);
    get_scene = std::make_unique<MockService<Get>>(node, "/get_planning_scene", cbg, lg);
    apply_scene = std::make_unique<MockService<Apply>>(node, "/apply_planning_scene", cbg, lg);
    install_defaults();

    safety_pub = node->create_publisher<gi::msg::SafetyStatus>("/safety/status", rclcpp::QoS(5).best_effort());
    js_pub = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::QoS(5).best_effort());
    odom_pub = node->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(5).best_effort());
    servo_pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", rclcpp::QoS(5).best_effort());
    cmd_pub = node->create_publisher<std_msgs::msg::String>("/bt/operator_command", rclcpp::QoS(10).reliable());
    sub_lock = node->create_subscription<std_msgs::msg::Bool>("/hold_chassis", rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(sm);
        lock_msgs.push_back({Clock::now(), m->data});
      });
    sub_zero = node->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel_hold", rclcpp::QoS(1).reliable(), [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(sm);
        const bool zero = m->linear.x == 0 && m->linear.y == 0 && m->linear.z == 0 && m->angular.x == 0 && m->angular.y == 0 && m->angular.z == 0;
        zero_msgs.push_back({Clock::now(), zero});
      });
    sub_mode = node->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/esp32_mode_controller/commands", rclcpp::QoS(10).reliable(), [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(sm);
        if (!m->data.empty()) {modes.push_back(static_cast<int>(m->data[0]));}
        log("mode:" + std::to_string(static_cast<int>(m->data.empty() ? -1 : m->data[0])));
      });
    sub_status = node->create_subscription<std_msgs::msg::String>("/bt/status", rclcpp::QoS(10).reliable(), [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(sm);
        status_texts.push_back(m->data);
      });
    timer = node->create_wall_timer(std::chrono::milliseconds(20), [this]() {publish();}, cbg);

    exec = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 6);
    exec->add_node(node);
    spinner = std::thread([this]() {exec->spin();});
  }
  ~MockWorld()
  {
    exec->cancel();
    spinner.join();
    move_arm.reset(); fjt.reset(); align.reset(); gripper.reset(); drive.reset(); inspect.reset();
  }

  // ---- ordered event log
  void log(const std::string & s)
  {
    std::lock_guard<std::mutex> lk(lm);
    events.emplace_back(++seq, s);
  }
  std::vector<std::pair<long, std::string>> eventsCopy() const {std::lock_guard<std::mutex> lk(lm); return events;}
  int count(const std::string & s) const
  {
    int n = 0;
    for (const auto & e : eventsCopy()) {if (e.second == s) {++n;}}
    return n;
  }
  long firstSeq(const std::string & s) const
  {
    for (const auto & e : eventsCopy()) {if (e.second == s) {return e.first;}}
    return -1;
  }
  void clearEvents() {std::lock_guard<std::mutex> lk(lm); events.clear();}

  // ---- sim state the publishers use
  gi::msg::SafetyStatus safetyOk() const
  {
    gi::msg::SafetyStatus s;
    s.healthy = true; s.link_ok = true; s.enabled = true; s.position_valid_arm = true; s.position_valid_steer = true;
    s.controllers_ok = true; s.clock_ok = true; s.battery_v = 12.0f;
    return s;
  }
  void setSafety(const gi::msg::SafetyStatus & s) {std::lock_guard<std::mutex> lk(sm); safety = s;}
  gi::msg::SafetyStatus getSafety() {std::lock_guard<std::mutex> lk(sm); return safety;}
  void say(const std::string & cmd)
  {
    std_msgs::msg::String m;
    m.data = cmd;
    cmd_pub->publish(m);
  }

  int nModes() {std::lock_guard<std::mutex> lk(sm); return static_cast<int>(modes.size());}
  std::vector<int> modesCopy() {std::lock_guard<std::mutex> lk(sm); return modes;}
  std::vector<std::string> statusTexts() {std::lock_guard<std::mutex> lk(sm); return status_texts;}
  // messages on /hold_chassis (bool) and /cmd_vel_hold (zero?) received in the last `ms`
  int lockMsgsSince(Clock::time_point t, bool value) {
    std::lock_guard<std::mutex> lk(sm); int n = 0; for (auto & m : lock_msgs) {if (m.t >= t && m.v == value) {++n;}} return n;}
  int zeroMsgsSince(Clock::time_point t, bool zero) {
    std::lock_guard<std::mutex> lk(sm); int n = 0; for (auto & m : zero_msgs) {if (m.t >= t && m.v == zero) {++n;}} return n;}

  Acm_t acmCopy() {std::lock_guard<std::mutex> lk(am); return acm;}
  void setAcm(const Acm_t & a) {std::lock_guard<std::mutex> lk(am); acm = a;}

  // ---- members (public for the tests)
  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr cbg;
  std::unique_ptr<MockAction<gi::action::MoveArm>> move_arm;
  std::unique_ptr<MockAction<Fjt>> fjt;
  std::unique_ptr<MockAction<gi::action::AlignAtStandoff>> align;
  std::unique_ptr<MockAction<Gripper>> gripper;
  std::unique_ptr<MockAction<gi::action::DriveSegment>> drive;
  std::unique_ptr<MockAction<gi::action::InspectWindow>> inspect;
  std::unique_ptr<MockService<std_srvs::srv::Trigger>> pause;
  std::unique_ptr<MockService<gi::srv::NextTarget>> next_target;
  std::unique_ptr<MockService<gi::srv::Blacklist>> blacklist;
  std::unique_ptr<MockService<gi::srv::RequeueBlacklisted>> requeue;
  std::unique_ptr<MockService<gi::srv::GetLookPose>> look_pose;
  std::unique_ptr<MockService<gi::srv::RefineCutPoint>> refine;
  std::unique_ptr<MockService<std_srvs::srv::Trigger>> perception_ready;
  std::unique_ptr<MockService<std_srvs::srv::Empty>> clear_octomap;
  std::unique_ptr<MockService<Get>> get_scene;
  std::unique_ptr<MockService<Apply>> apply_scene;

  // knobs
  std::atomic<double> joint_speed{0.0};         // rad/s reported in /joint_states velocity
  std::atomic<double> odom_speed{0.0};          // m/s
  std::atomic<bool> servo_noise{false};         // publish JointTrajectory on /arm_controller/joint_trajectory (Servo still active)
  std::atomic<bool> publish_safety{true};
  std::atomic<bool> publish_joints{true};
  std::vector<double> joint_pos{0.0, 1.4, -2.4, 0.0};   // stow
  std::atomic<bool> apply_refuse{false};
  std::atomic<int> apply_refuse_from{-1};       // refuse every apply with index >= this (0 based), -1 = never
  std::atomic<int> n_applies{0};
  std::vector<moveit_msgs::msg::AllowedCollisionMatrix> applied;   // every ACM received (am guarded)
  std::atomic<int> n_refine_ok{1000000};        // closeup/backup succeed while below this
  std::atomic<int> leaves_left{0};

private:
  struct StampedBool {Clock::time_point t; bool v;};
  void install_defaults()
  {
    pause->handler = [this](const std_srvs::srv::Trigger::Request &, std_srvs::srv::Trigger::Response & r) {r.success = pause_ok.load();};
    perception_ready->handler = [](const std_srvs::srv::Trigger::Request &, std_srvs::srv::Trigger::Response & r) {r.success = true; r.message = "mock";};
    move_arm->fill = [](const gi::action::MoveArm::Goal &, gi::action::MoveArm::Result & r) {
      r.success = true; r.error_code = 0; r.method = "m3d_cal"; r.duration_s = 0.02f;
    };
    move_arm->fill_abort = [](gi::action::MoveArm::Result & r) {r.success = false; r.error_code = 3; r.message = "mock abort";};
    gripper->fill = [](const Gripper::Goal & g, Gripper::Result & r) {r.reached_goal = true; r.stalled = false; r.position = g.command.position;};
    drive->fill = [](const gi::action::DriveSegment::Goal & g, gi::action::DriveSegment::Result & r) {r.success = true; r.travelled_m = g.distance_m;};
    drive->fill_abort = [](gi::action::DriveSegment::Result & r) {r.success = false; r.error_code = 3;};
    inspect->fill = [](const gi::action::InspectWindow::Goal &, gi::action::InspectWindow::Result & r) {r.success = true; r.n_confirmed = 1;};
    align->fill = [](const gi::action::AlignAtStandoff::Goal & g, gi::action::AlignAtStandoff::Result & r) {
      r.aligned = true; r.reason = 0; r.final_cut_point = g.cut_point; r.final_cut_point.pose.position.x += 0.001; r.servo_stopped = true;
    };
    look_pose->handler = [](const gi::srv::GetLookPose::Request &, gi::srv::GetLookPose::Response & r) {
      r.success = true; r.joint_goal = {0.25, 0.5, -1.0, -0.5};
    };
    refine->handler = [this](const gi::srv::RefineCutPoint::Request & q, gi::srv::RefineCutPoint::Response & r) {
      last_refine_mode = q.mode;
      if (q.mode == gi::srv::RefineCutPoint::Request::VERIFY_DETACHED) {r.success = true; r.detached = verify_detached.load(); r.reason = r.detached ? 0 : 9; return;}
      if (n_refine_ok.fetch_sub(1) > 0) {r.success = true; r.reason = 0; r.cut_point = q.coarse_cut; r.cut_point.pose.orientation.w = 1.0;}
      else {r.success = false; r.reason = 5; r.message = "petiole not found";}
    };
    next_target->handler = [this](const gi::srv::NextTarget::Request &, gi::srv::NextTarget::Response & r) {
      if (leaves_left.fetch_sub(1) > 0) {
        r.found = true;
        r.target.leaf_id = "leaf" + std::to_string(next_leaf++);
        r.target.side = "left";
        r.target.coarse_cut.header.frame_id = "base_footprint";
        r.target.coarse_cut.pose.position.x = 0.5; r.target.coarse_cut.pose.position.y = 0.3; r.target.coarse_cut.pose.position.z = 0.4;
        r.target.coarse_cut.pose.orientation.w = 1.0;
      } else {leaves_left = 0; r.found = false;}
    };
    requeue->handler = [](const gi::srv::RequeueBlacklisted::Request &, gi::srv::RequeueBlacklisted::Response & r) {r.n_requeued = 0;};
    blacklist->handler = [this](const gi::srv::Blacklist::Request & q, gi::srv::Blacklist::Response & r) {
      r.success = true; log("blacklist:" + q.leaf_id);
    };
    // ACM: two entries true that must survive; no <octomap> row (a real scene may or may not have it)
    acm.entry_names = {"base_link", "wrist_link", "right_blade_link", "left_blade_link"};
    acm.entry_values.resize(4);
    for (auto & row : acm.entry_values) {row.enabled.assign(4, false);}
    acm.entry_values[0].enabled[1] = acm.entry_values[1].enabled[0] = true;
    get_scene->handler = [this](const Get::Request &, Get::Response & r) {
      std::lock_guard<std::mutex> lk(am);
      r.scene.allowed_collision_matrix = acm;
      r.scene.is_diff = false;
    };
    apply_scene->handler = [this](const Apply::Request & q, Apply::Response & r) {
      const int idx = n_applies.fetch_add(1);
      const int from = apply_refuse_from.load();
      if (apply_refuse.load() || (from >= 0 && idx >= from)) {r.success = false; return;}
      std::lock_guard<std::mutex> lk(am);
      applied.push_back(q.scene.allowed_collision_matrix);
      apply_is_diff.push_back(q.scene.is_diff);
      if (q.scene.is_diff && !q.scene.allowed_collision_matrix.entry_names.empty()) {acm = q.scene.allowed_collision_matrix;}   // whole matrix replaces
      r.success = true;
    };
  }
  void publish()
  {
    const auto now = node->now();
    if (publish_safety.load()) {
      gi::msg::SafetyStatus s;
      {std::lock_guard<std::mutex> lk(sm); s = safety;}
      s.header.stamp = now;
      safety_pub->publish(s);
    }
    if (publish_joints.load()) {
      sensor_msgs::msg::JointState js;
      js.header.stamp = now;
      js.name = {"lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"};
      js.position = joint_pos;
      js.velocity.assign(4, joint_speed.load());
      js_pub->publish(js);
    }
    nav_msgs::msg::Odometry o;
    o.header.stamp = now;
    o.twist.twist.linear.x = odom_speed.load();
    odom_pub->publish(o);
    if (servo_noise.load()) {
      trajectory_msgs::msg::JointTrajectory t;
      t.joint_names = {"lift_joint"};
      servo_pub->publish(t);
    }
  }

public:
  std::atomic<bool> pause_ok{true};
  std::atomic<bool> verify_detached{true};
  std::atomic<int> last_refine_mode{-1};
  std::atomic<int> next_leaf{0};
  std::vector<bool> apply_is_diff;

private:
  mutable std::mutex lm, sm, am;
  std::vector<std::pair<long, std::string>> events;
  std::atomic<long> seq{0};
  gi::msg::SafetyStatus safety = safetyOk();
  std::vector<StampedBool> lock_msgs, zero_msgs;
  std::vector<int> modes;
  std::vector<std::string> status_texts;
  moveit_msgs::msg::AllowedCollisionMatrix acm;
  rclcpp::Publisher<gi::msg::SafetyStatus>::SharedPtr safety_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr servo_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_lock;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_zero;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_mode;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status;
  rclcpp::TimerBase::SharedPtr timer;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> exec;
  std::thread spinner;
};

// ------------------------------------------------------------------------------------------------ fixture: world + BT context
class Fixture
{
public:
  explicit Fixture(greenhouse_bt::BtParams p = greenhouse_bt::BtParams())
  {
    static std::atomic<int> counter{0};
    if (p.server_wait_ms == 1000) {p.server_wait_ms = 3000;}   // default raised for discovery; tests may set their own
    p.service_timeout_ms = 2000;
    world = std::make_unique<MockWorld>();
    auto node = std::make_shared<rclcpp::Node>("bt_test_" + std::to_string(counter++));
    ctx = std::make_shared<greenhouse_bt::BtContext>(node, p);
    exec = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
    exec->add_node(node);
    spinner = std::thread([this]() {exec->spin();});
    greenhouse_bt::registerAllNodes(factory, ctx);
    // the executor needs fresh safety / joint data and discovered servers before a test starts
    ready = waitFor([&]() {
        greenhouse_interfaces::msg::SafetyStatus s; sensor_msgs::msg::JointState j; double a;
        return ctx->safety.get(s, a) && ctx->joints.get(j, a) &&
               ctx->actionClient<gi::action::MoveArm>("/arm_commander/move_arm")->action_server_is_ready() &&
               ctx->actionClient<control_msgs::action::FollowJointTrajectory>("/arm_controller/follow_joint_trajectory")->action_server_is_ready() &&
               ctx->actionClient<control_msgs::action::GripperCommand>("/blade_controller/gripper_cmd")->action_server_is_ready() &&
               ctx->actionClient<gi::action::AlignAtStandoff>("/standoff_aligner/align")->action_server_is_ready();
      }, 10.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));   // let the service clients discover too
  }
  ~Fixture()
  {
    tree = BT::Tree();
    exec->cancel();
    spinner.join();
  }

  BT::Tree make(const std::string & body, bool with_blackboard_defaults = true)
  {
    const std::string xml = "<root BTCPP_format=\"4\" main_tree_to_execute=\"T\"><BehaviorTree ID=\"T\">" + body + "</BehaviorTree></root>";
    BT::Tree t = factory.createTreeFromText(xml);
    if (with_blackboard_defaults) {defaults(t.rootBlackboard());}
    return t;
  }
  void defaults(const BT::Blackboard::Ptr & bb)
  {
    bb->set<bool>("needs_homing", false);
    bb->set<int>("station_index", 0);
    bb->set<int>("n_stations", 1);
    bb->set<int>("n_levels", 2);
    bb->set<double>("station_spacing", 1.8);
    bb->set<unsigned int>("cut_timeout_ms", 15000u);
    bb->set<bool>("ack_before_drive", true);
    bb->set<bool>("spray_enabled", false);
    bb->set<std::string>("fault_reason", "");
  }
  // tick every `tick_ms` until the status is not RUNNING or the time is up (returns RUNNING on timeout)
  BT::NodeStatus run(BT::Tree & t, double timeout_s, int tick_ms = 10)
  {
    const auto t0 = Clock::now();
    BT::NodeStatus s = BT::NodeStatus::RUNNING;
    while (std::chrono::duration<double>(Clock::now() - t0).count() < timeout_s) {
      s = t.tickOnce();
      if (s != BT::NodeStatus::RUNNING) {return s;}
      std::this_thread::sleep_for(std::chrono::milliseconds(tick_ms));
    }
    return BT::NodeStatus::RUNNING;
  }
  // tick until pred() or timeout; false on timeout. The tree is not allowed to finish unless `allow_done`.
  template<class Pred>
  bool tickUntil(BT::Tree & t, Pred pred, double timeout_s, int tick_ms = 10)
  {
    const auto t0 = Clock::now();
    while (std::chrono::duration<double>(Clock::now() - t0).count() < timeout_s) {
      if (pred()) {return true;}
      const auto s = t.tickOnce();
      if (s != BT::NodeStatus::RUNNING && pred()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(tick_ms));
    }
    return pred();
  }

  std::unique_ptr<MockWorld> world;
  std::shared_ptr<greenhouse_bt::BtContext> ctx;
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
  bool ready = false;
private:
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> exec;
  std::thread spinner;
};

}  // namespace gbt_test
