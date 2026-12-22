// BtContext: everything the BT nodes share (one instance per process). Thread model (BT_DESIGN.md 6.2): the tick thread runs the
// tree; ROS callbacks run on the executor threads and only fill the caches below. Nobody waits on a future.
#pragma once
#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "greenhouse_bt/arm_ownership.hpp"
#include "greenhouse_bt/async_call.hpp"
#include "greenhouse_interfaces/action/move_arm.hpp"
#include "greenhouse_interfaces/msg/safety_status.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace greenhouse_bt
{

using SteadyClock = std::chrono::steady_clock;

// Set by every onHalted(). Any goal send while it is set is a violation of "onHalted never starts a motion" (pass rule B3).
inline thread_local bool g_in_halt = false;
struct HaltScope
{
  HaltScope() {g_in_halt = true;}
  ~HaltScope() {g_in_halt = false;}
};

// ESP32 modes of PROTOCOL.md (value written to the GPIO command esp32/mode_request).
enum EspMode : int { MODE_ENABLE = 1, MODE_HOLD = 2, MODE_HOME_ARM = 3, MODE_HOME_STEER = 4, MODE_CLEAR_FAULT = 5 };

struct BtParams
{
  // student decisions 2026-12-05
  double band_height_m = 0.05;
  int cut_timeout_ms = 60000;   // student 2026-12-22 (was 15000)
  // DIAGNOSTIC, SIMULATION ONLY (student request 2026-12-06 "bypass every safety guard for now"): SystemHealthy / the fault latch / the
  // homing gate log what they would have stopped and let the mission go on. Set only by a5_sim.launch.py safety_bypass:=true; never on
  // the real robot (real launches do not declare it). A run with it is context only, never a result.
  bool sim_safety_bypass = false;
  bool ack_before_drive = true;
  bool spray_enabled = false;
  // geometry (mission.yaml levels, safe_pose); lift in metres of lift travel
  double z_start = 0.20;
  double z_max = 0.35;
  double safe_x = 0.30;
  double safe_y = 0.26;
  double tcp_z_at_lift0 = 0.2151;      // arm_ik.fk([0,0,0,0]) z, frame base_link (tools/arm_ik.py)
  double cut_pitch_rad = -1.0471976;   // ASSUMED -60 deg (nose down), sign convention to be agreed with M
  double precut_standoff_m = 0.030;
  double safe_pitch_rad = 0.0;
  // CANDIDATE (RULES A5-P3 amendment 6, speed-up B): announce the RetractToSafe target to move_arm_server when the 30 mm retract starts,
  // so it can plan that transit while the retract runs. false = no announcement (the earlier behaviour).
  bool transit_prefetch = false;
  double shear_open_rad = 0.1745;       // mission.py BLADE_OPEN / controllers.yaml
  double shear_closed_rad = 0.0;
  // A close faster than this had nothing between the jaws (simulation: 0.10-0.17 s without, 1.02-1.92 s with a loose leaf). 0 = off, the time is
  // only logged: the real shear reports the commanded angle, and in the simulator healthy stalks have no resistance, so there "empty" can be a healthy stalk.
  double shear_empty_close_s = 0.0;
  double shear_effort = 1.566;          // mission.py BLADE_EFF
  // names
  std::string mode_command_topic = "/esp32_mode_controller/commands";
  std::string servo_pause_service = "/servo_node/pause_servo";
  std::string move_arm_action = "/arm_commander/move_arm";
  std::string blade_action = "/blade_controller/gripper_cmd";
  std::string fjt_action = "/arm_controller/follow_joint_trajectory";
  std::vector<std::string> octomap_links = {"right_blade_link", "left_blade_link"};
  std::vector<std::string> arm_joint_names = {"lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"};
  std::vector<double> stow_joints = {0.0, 1.4, -2.4, 0.0};
  // timing
  int server_wait_ms = 1000;           // how long a node waits for a missing server before FAILURE
  int service_timeout_ms = 2000;
  int look_timeout_ms = 2000;      // answer of /perception/get_look_pose; camera mode sets a longer hang guard (a close-up angle took 3 s to plan in real_c10)
  double refine_timeout_s = 3.0;   // close-up refine answer: service budget 1.5 s plus margin; camera mode sets a longer hang guard
  int servo_quiet_ms = 100;            // HaltArmTrajectory: no Servo output for this long (S uses 68 ms)
  double still_speed = 0.01;           // rad/s or m/s: joint "stopped" (controllers.yaml stopped_velocity_tolerance)
  int cancel_wait_ms = 500;            // wait for a Cancelling arm to become Idle before a fault
  double chassis_rate_hz = 10.0;
  double safety_max_age_ms = 200.0;
  bool servo_required = true;          // false only for benches without a servo_node (pause_servo is then skipped)
  double arm_goal_timeout_s = 20.0;    // goal.timeout_s 15 + margin; then the goal is cancelled and the arm stays 'Cancelling' until it has ended
  // Low battery (student decision B-Q5: stop after the current leaf). ASSUMED: 11.0 V = lower end of the range the drive was designed for; replace
  // it with the value of the battery datasheet. Not measured (NaN, 0) = no stop. A dip shorter than battery_low_s (a motor starts) does not count.
  double battery_min_v = 11.0;
  double battery_low_s = 5.0;
};

template<class T>
struct Cached
{
  mutable std::mutex m;
  T v{};
  SteadyClock::time_point t{};
  bool valid = false;
  void set(const T & x) {std::lock_guard<std::mutex> lk(m); v = x; t = SteadyClock::now(); valid = true;}
  // returns false when never received; age_ms is the age of the newest sample
  bool get(T & out, double & age_ms) const
  {
    std::lock_guard<std::mutex> lk(m);
    if (!valid) {return false;}
    out = v;
    age_ms = std::chrono::duration<double, std::milli>(SteadyClock::now() - t).count();
    return true;
  }
};

class FaultLatch
{
public:
  void raise(const std::string & reason);   // keeps the FIRST reason
  void setBypass(bool on);                   // sim_safety_bypass: raise() only records the reason (lastBypassed), never latches
  std::string lastBypassed() const;
  void clear();
  bool isSet() const;
  std::string reason() const;
  int raiseCount() const;
private:
  mutable std::mutex m_;
  bool set_ = false;
  std::string reason_;
  int count_ = 0;
  bool bypass_ = false;
  std::string last_bypassed_;
};

// What is known about the shear jaws (see jaws.hpp). Only the result of the NEWEST command counts: a late answer of an older one is ignored.
enum class Jaws { Unknown, Open, Closed, MayHold };
class JawState
{
public:
  std::uint64_t commanded(bool close) {std::lock_guard<std::mutex> lk(m_); if (close) {s_ = Jaws::MayHold;} return ++seq_;}
  void confirmed(std::uint64_t seq, Jaws s) {std::lock_guard<std::mutex> lk(m_); if (seq == seq_) {s_ = s;}}
  Jaws get() const {std::lock_guard<std::mutex> lk(m_); return s_;}
private:
  mutable std::mutex m_;
  Jaws s_ = Jaws::Unknown;
  std::uint64_t seq_ = 0;
};

std::string jsonEscape(const std::string & s);   // the inside of a JSON string

struct Event
{
  double t_wall = 0.0;
  double t_ros = 0.0;
  std::string name;
  std::string detail;
};

class BtContext
{
public:
  using ApplyScene = moveit_msgs::srv::ApplyPlanningScene;

  BtContext(rclcpp::Node::SharedPtr node, const BtParams & p);

  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr cbg;      // one mutually exclusive group: the callbacks only fill caches / futures
  BtParams p;
  ArmOwnership arm;
  FaultLatch latch;
  std::shared_ptr<JawState> jaws = std::make_shared<JawState>();
  std::atomic<int> halt_violations{0};
  std::atomic<double> current_lift_m{0.0};   // lift of the last MoveToLevel / StepUp (RetractToSafe goes back to this level)
  std::string current_side;                  // side of the last safe-pose goal (tick thread only; RetractToSafe prefetch target)
  void prefetch(const greenhouse_interfaces::action::MoveArm::Goal & g) {if (prefetch_pub_) {prefetch_pub_->publish(g);}}

  // ---- caches (filled by callbacks) ----
  Cached<greenhouse_interfaces::msg::SafetyStatus> safety;
  std::atomic<std::uint64_t> homing_msgs{0};    // /safety/status messages with homing = true (a homing shorter than one tick is still seen)
  Cached<sensor_msgs::msg::JointState> joints;
  Cached<nav_msgs::msg::Odometry> odom;
  Cached<action_msgs::msg::GoalStatusArray> fjt_status;
  Cached<action_msgs::msg::GoalStatusArray> move_arm_status;
  Cached<int> servo_output_seen;               // value unused, the receive time is what counts

  // ---- helpers ----
  template<class Srv>
  AsyncCall<Srv> makeCall(const std::string & name)
  {
    return AsyncCall<Srv>(node->create_client<Srv>(name, rmw_qos_profile_services_default, cbg));
  }
  template<class A>
  typename rclcpp_action::Client<A>::SharedPtr actionClient(const std::string & name)
  {
    std::lock_guard<std::mutex> lk(clients_m_);
    auto it = action_clients_.find(name);
    if (it != action_clients_.end()) {return std::static_pointer_cast<rclcpp_action::Client<A>>(it->second);}
    auto c = rclcpp_action::create_client<A>(node, name, cbg);
    action_clients_[name] = c;
    return c;
  }

  // Motion goals must never start inside onHalted(). Returns false (and counts a violation) when called from a halt.
  bool allowMotionSend(const std::string & who);

  // ---- chassis hold (twist_mux lock + explicit zero, board B2, D2) ----
  void setLock(bool locked) {lock_.store(locked);}
  void setZeroHold(bool on) {zero_.store(on);}
  void holdChassis() {setLock(true); setZeroHold(true);}
  void releaseChassis() {setLock(false); setZeroHold(false);}
  bool lockValue() const {return lock_.load();}
  bool zeroHoldValue() const {return zero_.load();}

  // ---- operator input (/bt/operator_command) ----
  std::uint64_t commandSeq() const;
  bool commandSince(const std::string & cmd, std::uint64_t since_seq) const;

  // ---- outputs ----
  void sendMode(int mode);                       // esp32/mode_request via esp32_mode_controller (ModeRequestController)
  void notify(const std::string & text);         // /bt/status + log
  void emit(const std::string & name, const std::string & detail = "");   // event log (milestones for the time budgets)
  std::vector<Event> events() const;

  // ---- safety helpers ----
  // true when the newest /safety/status is young enough and healthy; reason filled otherwise
  // NOTE (board D3): D's `healthy` is also false while position_valid_* is false or homing runs, so the homing sweep must not be
  // guarded by it. systemHealthy() recomputes from the raw flags: link, enabled, no estop / watchdog / fault, controllers_ok,
  // clock_ok; position_valid_arm only counts while the arm is moving (PlannedMotion / ServoActive).
  bool systemHealthy(double max_age_ms, std::string & reason) const;      // with p.sim_safety_bypass: always true (logged)
  bool systemHealthyRaw(double max_age_ms, std::string & reason) const;   // the guard itself, never bypassed
  // the same flags without the arm-state term (operator gates, homing): hardware is up and fault-free
  // battery below p.battery_min_v for longer than p.battery_low_s; v = the newest voltage
  bool batteryLow(double & v) const;
  static bool hardwareOk(const greenhouse_interfaces::msg::SafetyStatus & s, std::string & reason);
  // max |joint speed| over the arm joints [rad/s, m/s]; negative when unknown (fail closed)
  double maxJointSpeed() const;

  // ---- critical ACM restores (async, on halt): raise the latch when the answer is bad or missing ----
  // `after`: when set, `start` (which sends the restore on `call`) runs only once `after` is no longer pending, so a restore never
  // overtakes an apply that is still in flight (ordered restore).
  void watchRestore(
    std::shared_ptr<AsyncCall<ApplyScene>> call, double timeout_s, const std::string & what,
    std::shared_ptr<AsyncCall<ApplyScene>> after = nullptr, std::function<void()> start = nullptr);
  int outstandingRestores() const;

  // ---- per-leaf data the tree does not carry ----
  void rememberLeaf(const std::string & id, const geometry_msgs::msg::PoseStamped & coarse, const std::string & side);
  bool leafPose(const std::string & id, geometry_msgs::msg::PoseStamped & out) const;

private:
  void tick10Hz();
  void noteBattery(double v);
  mutable std::mutex batt_m_;
  double batt_v_ = 0.0;
  bool batt_low_ = false;
  SteadyClock::time_point batt_low_since_;
  void pollRestores();

  std::mutex clients_m_;
  std::map<std::string, std::shared_ptr<void>> action_clients_;

  std::atomic<bool> lock_{true};     // locked from process start: a dead or absent BT keeps the chassis locked (D2)
  std::atomic<bool> zero_{true};
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lock_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr zero_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr events_pub_;
  rclcpp::Publisher<greenhouse_interfaces::action::MoveArm::Goal>::SharedPtr prefetch_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;

  struct PrevJoint
  {
    std::mutex m;
    sensor_msgs::msg::JointState js;
    SteadyClock::time_point t;
    bool have = false;
    double derived = -1.0;   // finite-difference max speed, used when /joint_states carries no velocity
  };
  mutable PrevJoint pj_;

  mutable std::mutex cmd_m_;
  std::uint64_t cmd_seq_ = 0;
  std::deque<std::pair<std::uint64_t, std::string>> cmds_;

  mutable std::mutex ev_m_;
  mutable std::mutex bypass_m_;              // sim_safety_bypass log (once per new reason)
  mutable std::string last_bypass_reason_;
  std::vector<Event> events_;

  struct Watch
  {
    std::shared_ptr<AsyncCall<ApplyScene>> call;
    SteadyClock::time_point deadline;
    std::string what;
    std::shared_ptr<AsyncCall<ApplyScene>> after;
    std::function<void()> start;
    bool started = true;
    double timeout_s = 1.0;
  };
  mutable std::mutex watch_m_;
  std::vector<Watch> watches_;

  mutable std::mutex leaf_m_;
  std::map<std::string, geometry_msgs::msg::PoseStamped> leaves_;
};

}  // namespace greenhouse_bt
