// Conditions, sync nodes, base / operator / homing nodes (BT_DESIGN.md 3.2 and 3.3).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "greenhouse_bt/jaws.hpp"
#include "greenhouse_bt/nodes.hpp"
#include "greenhouse_bt/ros_nodes.hpp"

namespace greenhouse_bt
{

std::string ackPrompt(const std::string & purpose, bool needs_homing, int station_index)
{
  if (purpose == "start_row") {
    // after a SafeStop the mission goes on at the station where it stopped
    std::string t = "START ROW: align the robot at " + (station_index > 0 ? "station " + std::to_string(station_index + 1) + " of the row (the mission continues there)" : std::string("the first station")) +
      " (teleop is released), then acknowledge.";
    if (needs_homing) {
      t += " THE ARM MUST BE HOMED FIRST AND THE HOMING IS A BLIND SWEEP: the lift, shoulder and elbow move toward their lower "
        "limits without any plant or obstacle check. Make sure the arm area is clear of plants and people before you acknowledge.";
    }
    return t;
  }
  if (purpose == "clear_to_drive") {
    return "CLEAR TO DRIVE: the arm is stowed. Check the path to the next station, then acknowledge to start DriveSegment.";
  }
  return "OPERATOR ACKNOWLEDGE (" + purpose + ")";
}

namespace
{

// ---------------------------------------------------------------------------------------------------------------- conditions
class SystemHealthy : public BT::ConditionNode
{
public:
  SystemHealthy(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("max_age_ms", 200, "fail if the newest /safety/status is older than this (fail closed)"),
      BT::OutputPort<std::string>("reason", "first failing item")};
  }
  BT::NodeStatus tick() override
  {
    int max_age = 200;
    getInput("max_age_ms", max_age);
    std::string reason;
    if (ctx_->systemHealthy(max_age, reason)) {return BT::NodeStatus::SUCCESS;}
    setOutput("reason", reason);
    return BT::NodeStatus::FAILURE;
  }
private:
  CtxPtr ctx_;
};

// Checked before each leaf and before each drive, never inside a cut (student decision B-Q5: stop after the current leaf).
class BatteryOk : public BT::ConditionNode
{
public:
  BatteryOk(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    double v = 0.0;
    if (!ctx_->batteryLow(v)) {return BT::NodeStatus::SUCCESS;}
    char b[80];
    std::snprintf(b, sizeof(b), "battery low: %.1f V (limit %.1f V)", v, ctx_->p.battery_min_v);
    ctx_->latch.raise(b);
    return BT::NodeStatus::FAILURE;
  }
private:
  CtxPtr ctx_;
};

class IsArmStowed : public BT::ConditionNode
{
public:
  IsArmStowed(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("tol_m", 0.002, "lift tolerance (goal gate 2 mm)"),
      BT::InputPort<double>("tol_deg", 1.0, "revolute tolerance (goal gate 1 deg)")};
  }
  BT::NodeStatus tick() override
  {
    double tol_m = 0.002, tol_deg = 1.0;
    getInput("tol_m", tol_m);
    getInput("tol_deg", tol_deg);
    sensor_msgs::msg::JointState js;
    double age = 0.0;
    if (!ctx_->joints.get(js, age) || age > 500.0) {return BT::NodeStatus::FAILURE;}
    const auto & names = ctx_->p.arm_joint_names;
    for (std::size_t k = 0; k < names.size(); ++k) {
      auto it = std::find(js.name.begin(), js.name.end(), names[k]);
      if (it == js.name.end()) {return BT::NodeStatus::FAILURE;}
      const std::size_t i = static_cast<std::size_t>(it - js.name.begin());
      if (i >= js.position.size()) {return BT::NodeStatus::FAILURE;}
      const double err = std::abs(js.position[i] - ctx_->p.stow_joints[k]);
      const double tol = (k == 0) ? tol_m : tol_deg * M_PI / 180.0;
      if (err > tol) {return BT::NodeStatus::FAILURE;}
    }
    return BT::NodeStatus::SUCCESS;
  }
private:
  CtxPtr ctx_;
};

class RowEndReached : public BT::ConditionNode
{
public:
  RowEndReached(const std::string & n, const BT::NodeConfig & c) : BT::ConditionNode(n, c) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("station_index", "0-based index of the station just processed"),
      BT::InputPort<int>("n_stations", "stations in this row"),
      BT::OutputPort<bool>("row_end", "true when station_index + 1 >= n_stations")};
  }
  BT::NodeStatus tick() override
  {
    int i = 0, n = 0;
    if (!getInput("station_index", i) || !getInput("n_stations", n)) {return BT::NodeStatus::FAILURE;}
    const bool end = (i + 1 >= n);
    setOutput("row_end", end);
    return end ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// ---------------------------------------------------------------------------------------------------------------- sync nodes
class NotifyFault : public BT::SyncActionNode
{
public:
  NotifyFault(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("reason", "text for the operator")};}
  BT::NodeStatus tick() override
  {
    std::string r;
    getInput("reason", r);
    if (r.empty()) {r = ctx_->latch.reason();}
    if (r.empty()) {   // Phase 3: fall back to the newest node_failure event (a failing child that did not set @fault_reason)
      const auto ev = ctx_->events();
      for (auto it = ev.rbegin(); it != ev.rend(); ++it) {
        if (it->name == "node_failure") {r = it->detail; break;}
      }
    }
    if (r.empty()) {r = "unknown (no reason recorded)";}
    ctx_->notify("FAULT: " + r + ". Operator: send 'reset' on /bt/operator_command after checking the robot.");
    ctx_->emit("fault_notified", r);
    return BT::NodeStatus::SUCCESS;
  }
private:
  CtxPtr ctx_;
};

class RaiseFault : public BT::SyncActionNode
{
public:
  RaiseFault(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("reason")};}
  BT::NodeStatus tick() override
  {
    std::string r;
    getInput("reason", r);
    ctx_->latch.raise(r.empty() ? "RaiseFault" : r);
    return BT::NodeStatus::SUCCESS;
  }
private:
  CtxPtr ctx_;
};

class LogWindowResult : public BT::SyncActionNode
{
public:
  LogWindowResult(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("side"), BT::InputPort<int>("z_level")};}
  BT::NodeStatus tick() override
  {
    std::string side;
    int z = 0;
    getInput("side", side);
    getInput("z_level", z);
    ctx_->emit("window_done", side + " band " + std::to_string(z));
    return BT::NodeStatus::SUCCESS;
  }
private:
  CtxPtr ctx_;
};

class ReleaseChassis : public BT::SyncActionNode
{
public:
  ReleaseChassis(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    ctx_->releaseChassis();
    ctx_->emit("chassis_released");
    return BT::NodeStatus::SUCCESS;
  }
private:
  CtxPtr ctx_;
};

// Q1: the sprayer is a disabled stub. With spray_enabled=true there is no hardware behind it: FAILURE, never a silent success.
class SprayStub : public BT::SyncActionNode
{
public:
  SprayStub(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::SyncActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::BidirectionalPort<int>("pesticide_id", "stub: 0")};}
  BT::NodeStatus tick() override
  {
    if (ctx_->p.spray_enabled) {
      RCLCPP_ERROR(ctx_->node->get_logger(), "%s: spray_enabled is true but there is no sprayer hardware (Q1 stub)", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (name() == "SelectPesticide") {setOutput("pesticide_id", 0);}
    RCLCPP_INFO(ctx_->node->get_logger(), "%s: sprayer disabled", name().c_str());
    return BT::NodeStatus::SUCCESS;
  }
private:
  CtxPtr ctx_;
};

// ---------------------------------------------------------------------------------------------------------------- settle
class SettlePose : public BT::StatefulActionNode
{
public:
  SettlePose(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("settle_ms", 300, "joint speeds below the limit for this long"),
      BT::InputPort<double>("timeout_s", 3.0, "ASSUMED")};
  }
  BT::NodeStatus onStart() override {t0_ = SteadyClock::now(); quiet_since_.reset(); return onRunning();}
  BT::NodeStatus onRunning() override
  {
    int settle_ms = 300;
    double to = 3.0;
    getInput("settle_ms", settle_ms);
    getInput("timeout_s", to);
    const double v = ctx_->maxJointSpeed();
    const auto now = SteadyClock::now();
    if (v >= 0.0 && v < ctx_->p.still_speed) {
      if (!quiet_since_) {quiet_since_ = now;}
      if (std::chrono::duration<double, std::milli>(now - *quiet_since_).count() >= settle_ms) {return BT::NodeStatus::SUCCESS;}
    } else {
      quiet_since_.reset();
    }
    if (std::chrono::duration<double>(now - t0_).count() > to) {return BT::NodeStatus::FAILURE;}
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {HaltScope hs; quiet_since_.reset();}
private:
  CtxPtr ctx_;
  SteadyClock::time_point t0_;
  std::optional<SteadyClock::time_point> quiet_since_;
};

// ---------------------------------------------------------------------------------------------------------------- chassis
class HoldChassis : public BT::StatefulActionNode
{
public:
  HoldChassis(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("wait_settled", true, "false in SafeStop: engage the lock only"),
      BT::InputPort<int>("settle_ms", 300, "speed below the limit for this long"),
      BT::InputPort<double>("hold_v_mps", 0.005, "BT XML value; mission.yaml uses 0.001 on ground truth"),
      BT::InputPort<double>("timeout_s", 15.0, "as mission.py hold_chassis")};
  }
  BT::NodeStatus onStart() override
  {
    ctx_->holdChassis();   // lock + explicit zero Twist on /cmd_vel_hold (10 Hz, priority 255)
    bool wait = true;
    getInput("wait_settled", wait);
    if (!wait) {return BT::NodeStatus::SUCCESS;}
    t0_ = SteadyClock::now();
    slow_since_.reset();
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    int settle_ms = 300;
    double vmax = 0.005, to = 15.0;
    getInput("settle_ms", settle_ms);
    getInput("hold_v_mps", vmax);
    getInput("timeout_s", to);
    nav_msgs::msg::Odometry o;
    double age = 0.0;
    const auto now = SteadyClock::now();
    if (ctx_->odom.get(o, age) && age < 500.0) {
      const double v = std::hypot(o.twist.twist.linear.x, o.twist.twist.linear.y);
      if (v < vmax) {
        if (!slow_since_) {slow_since_ = now;}
        if (std::chrono::duration<double, std::milli>(now - *slow_since_).count() >= settle_ms) {
          ctx_->emit("HoldSettled");
          return BT::NodeStatus::SUCCESS;
        }
      } else {
        slow_since_.reset();
      }
    } else {
      slow_since_.reset();   // no odometry: not settled (fail closed)
    }
    if (std::chrono::duration<double>(now - t0_).count() > to) {
      ctx_->emit("node_failure", "HoldChassis: chassis did not settle");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {HaltScope hs;}   // the lock stays engaged: the safe side
private:
  CtxPtr ctx_;
  SteadyClock::time_point t0_;
  std::optional<SteadyClock::time_point> slow_since_;
};

// ---------------------------------------------------------------------------------------------------------------- operator
bool preflightOk(const greenhouse_interfaces::msg::SafetyStatus & s)
{
  std::string why;
  return BtContext::hardwareOk(s, why);   // position_valid_* is NOT required: the operator ack comes before homing
}

class WaitForOperatorAck : public BT::StatefulActionNode
{
public:
  WaitForOperatorAck(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("purpose", "start_row", "start_row or clear_to_drive"),
      BT::InputPort<bool>("enabled", true, "false = SUCCESS at once (gate switched off)"),
      BT::InputPort<bool>("needs_homing", false, "true: the prompt names the blind homing sweep"),
      BT::InputPort<int>("station_index", 0, "0-based; above 0 the prompt names the station where the mission continues")};
  }
  BT::NodeStatus onStart() override
  {
    bool enabled = true;
    getInput("enabled", enabled);
    if (!enabled) {return BT::NodeStatus::SUCCESS;}
    getInput("purpose", purpose_);
    bool nh = false;
    getInput("needs_homing", nh);
    since_ = ctx_->commandSeq();
    ack_ = false;
    last_prompt_.reset();
    if (purpose_ == "start_row") {ctx_->releaseChassis();}   // the operator aligns the robot with teleop
    int station = 0;
    getInput("station_index", station);
    text_ = ackPrompt(purpose_, nh, station);
    prompt(text_);
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    if (!ack_ && ctx_->commandSince("ack", since_)) {ack_ = true;}
    // /bt/status is volatile: a listener that was not yet matched when the prompt was sent (live run p3_valid1: the operator never saw
    // START ROW and the row never started) would wait forever. Re-send the pending prompt every kRepromptS while no ack has arrived.
    // Acks sent before this node started never count (since_), so a repeated prompt cannot confirm a later one.
    if (!ack_ && last_prompt_ &&
      std::chrono::duration<double>(SteadyClock::now() - *last_prompt_).count() >= kRepromptS)
    {
      prompt(text_);
    }
    if (ack_) {
      greenhouse_interfaces::msg::SafetyStatus s;
      double age = 0.0;
      if (ctx_->safety.get(s, age) && age < ctx_->p.safety_max_age_ms && preflightOk(s)) {
        ctx_->emit("operator_ack", purpose_);
        return BT::NodeStatus::SUCCESS;
      }
      prompt("Acknowledged, but preflight is not OK (healthy, link, enabled, no e-stop, no fault, controllers): waiting.");
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {HaltScope hs;}
private:
  void prompt(const std::string & t)
  {
    const auto now = SteadyClock::now();
    if (!last_prompt_ || std::chrono::duration<double>(now - *last_prompt_).count() > 2.0) {
      ctx_->notify(t);
      last_prompt_ = now;
    }
  }
  static constexpr double kRepromptS = 5.0;
  CtxPtr ctx_;
  std::string purpose_;
  std::string text_;
  std::uint64_t since_ = 0;
  bool ack_ = false;
  std::optional<SteadyClock::time_point> last_prompt_;
};

class HandBackToOperator : public BT::StatefulActionNode
{
public:
  HandBackToOperator(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("summary"),
      BT::InputPort<bool>("wait_for_ack", false, "true = RUNNING until the operator says 'aligned' (abort = FAILURE)")};
  }
  BT::NodeStatus onStart() override
  {
    std::string s;
    getInput("summary", s);
    bool wait = false;
    getInput("wait_for_ack", wait);
    ctx_->releaseChassis();
    ctx_->notify("HAND BACK: " + s);
    if (!wait) {return BT::NodeStatus::SUCCESS;}
    since_ = ctx_->commandSeq();
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if (ctx_->commandSince("aligned", since_)) {return BT::NodeStatus::SUCCESS;}
    if (ctx_->commandSince("abort", since_)) {return BT::NodeStatus::FAILURE;}
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {HaltScope hs;}
private:
  CtxPtr ctx_;
  std::uint64_t since_ = 0;
};

class WaitForOperatorReset : public BT::StatefulActionNode
{
public:
  WaitForOperatorReset(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::BidirectionalPort<bool>("needs_homing")};}
  BT::NodeStatus onStart() override
  {
    since_ = ctx_->commandSeq();
    reset_ = false;
    last_mode_.reset();
    setOutput("needs_homing", true);   // incremental encoders: every SafeStop is followed by homing (student decision 8)
    ctx_->notify("SAFE STOP. The arm is halted and will be re-homed (blind sweep) after the reset. Send 'reset' on /bt/operator_command.");
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    if (!reset_ && ctx_->commandSince("reset", since_)) {reset_ = true;}
    if (!reset_) {return BT::NodeStatus::RUNNING;}
    greenhouse_interfaces::msg::SafetyStatus s;
    double age = 0.0;
    if (!ctx_->safety.get(s, age) || age > ctx_->p.safety_max_age_ms) {return BT::NodeStatus::RUNNING;}
    if (s.estop) {return BT::NodeStatus::RUNNING;}   // the physical button is still pressed
    const auto now = SteadyClock::now();
    const bool may_send = !last_mode_ || std::chrono::duration<double>(now - *last_mode_).count() > 0.5;
    if (s.fault && may_send) {ctx_->sendMode(MODE_CLEAR_FAULT); last_mode_ = now; return BT::NodeStatus::RUNNING;}
    if (!s.fault && !s.enabled && may_send) {ctx_->sendMode(MODE_ENABLE); last_mode_ = now; return BT::NodeStatus::RUNNING;}
    if (preflightOk(s)) {
      ctx_->latch.clear();
      ctx_->arm.resetFromHalted();
      setOutput("needs_homing", true);
      ctx_->emit("operator_reset");
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {HaltScope hs;}
private:
  CtxPtr ctx_;
  std::uint64_t since_ = 0;
  bool reset_ = false;
  std::optional<SteadyClock::time_point> last_mode_;
};

// ---------------------------------------------------------------------------------------------------------------- homing
// HomeArmIfNeeded / HomeSteeringIfNeeded. The arm encoders are incremental, so needs_homing (set after every E-stop / SafeStop)
// forces homing even if the firmware still believes position_valid_arm.
class HomeIfNeeded : public BT::StatefulActionNode
{
public:
  HomeIfNeeded(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx, bool arm)
  : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)), arm_(arm) {}
  static BT::PortsList armPorts()
  {
    return {BT::BidirectionalPort<bool>("needs_homing", "homing runs when true OR position_valid_arm is false; cleared on success"),
      BT::InputPort<double>("timeout_s", 60.0, "ASSUMED: the homing routine is not written yet")};
  }
  static BT::PortsList steerPorts() {return {BT::InputPort<double>("timeout_s", 30.0, "ASSUMED")};}

  BT::NodeStatus onStart() override
  {
    greenhouse_interfaces::msg::SafetyStatus s;
    double age = 0.0;
    if (!ctx_->safety.get(s, age) || age > ctx_->p.safety_max_age_ms) {
      RCLCPP_WARN(ctx_->node->get_logger(), "%s: no fresh /safety/status, cannot decide: FAILURE", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    bool needs = false;
    if (arm_) {getInput("needs_homing", needs);}
    const bool valid = arm_ ? s.position_valid_arm : s.position_valid_steer;
    if (!needs && valid) {return BT::NodeStatus::SUCCESS;}
    if (s.estop || s.fault || !s.enabled) {
      RCLCPP_WARN(ctx_->node->get_logger(), "%s: hardware not ready (estop/fault/disabled)", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    if (arm_) {
      auto g = ctx_->arm.acquireHoming();
      if (!g.ok) {ctx_->latch.raise(g.why); return BT::NodeStatus::FAILURE;}
      token_ = g.token;
    }
    valid0_ = valid;
    sent_ = false;
    jaws_.reset();
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    double to = arm_ ? 60.0 : 30.0;
    getInput("timeout_s", to);
    if (!sent_) {
      // the arm homing is a blind sweep: jaws that may still hold a stalk are opened first
      const auto js = arm_ ? jaws_.step(ctx_, false, name()) : BT::NodeStatus::SUCCESS;
      if (js != BT::NodeStatus::SUCCESS) {return js == BT::NodeStatus::RUNNING ? js : end(false);}
      homing_msgs0_ = ctx_->homing_msgs.load();
      t0_ = SteadyClock::now();
      ctx_->sendMode(arm_ ? MODE_HOME_ARM : MODE_HOME_STEER);
      ctx_->emit(arm_ ? "homing_arm_start" : "homing_steer_start");
      sent_ = true;
      return BT::NodeStatus::RUNNING;
    }
    greenhouse_interfaces::msg::SafetyStatus s;
    double age = 0.0;
    const double el = std::chrono::duration<double>(SteadyClock::now() - t0_).count();
    if (!ctx_->safety.get(s, age) || age > ctx_->p.safety_max_age_ms || s.estop || s.fault) {return end(false);}
    const bool valid = arm_ ? s.position_valid_arm : s.position_valid_steer;
    // Proof that the firmware did it: homing was reported, or the position became valid. "Valid" alone proves nothing: the encoders keep it true.
    const bool started = ctx_->homing_msgs.load() > homing_msgs0_ || (!valid0_ && valid);
    if (started && !s.homing && valid) {return end(true);}
    if (!started && el > kStartTimeoutS) {
      ctx_->emit("node_failure", name() + ": the ESP32 did not start homing (request lost or refused)");
      return end(false);
    }
    if (el > to) {return end(false);}
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override
  {
    HaltScope hs;
    ctx_->sendMode(MODE_HOLD);   // a message, not a motion: the firmware stops the homing routine
    if (arm_) {ctx_->arm.release(token_);}
  }
private:
  BT::NodeStatus end(bool ok)
  {
    if (arm_) {ctx_->arm.release(token_);}
    if (!ok) {ctx_->sendMode(MODE_HOLD); return BT::NodeStatus::FAILURE;}
    if (arm_) {setOutput("needs_homing", false);}
    ctx_->emit(arm_ ? "homing_arm_done" : "homing_steer_done");
    return BT::NodeStatus::SUCCESS;
  }
  CtxPtr ctx_;
  bool arm_;
  std::uint64_t token_ = 0;
  static constexpr double kStartTimeoutS = 2.0;   // ASSUMED: request -> homing = true takes a few cycles
  std::uint64_t homing_msgs0_ = 0;
  bool valid0_ = false, sent_ = false;
  JawOpener jaws_;
  SteadyClock::time_point t0_;
};

}  // namespace

void registerBasicNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx)
{
  f.registerNodeType<SystemHealthy>("SystemHealthy", ctx);
  f.registerNodeType<BatteryOk>("BatteryOk", ctx);
  f.registerNodeType<IsArmStowed>("IsArmStowed", ctx);
  f.registerNodeType<RowEndReached>("RowEndReached");
  f.registerNodeType<NotifyFault>("NotifyFault", ctx);
  f.registerNodeType<RaiseFault>("RaiseFault", ctx);
  f.registerNodeType<LogWindowResult>("LogWindowResult", ctx);
  f.registerNodeType<ReleaseChassis>("ReleaseChassis", ctx);
  for (const char * id : {"CloseAllValves", "SelectPesticide", "AimSprayer", "Spray"}) {
    BT::PortsList ports;
    if (std::string(id) == "SelectPesticide") {ports = {BT::OutputPort<int>("pesticide_id", "stub: 0")};}
    if (std::string(id) == "AimSprayer" || std::string(id) == "Spray") {ports = {BT::InputPort<int>("pesticide_id")};}
    f.registerNodeType<SprayStub>(id, ports, ctx);
  }
  f.registerNodeType<SettlePose>("SettlePose", ctx);
  f.registerNodeType<HoldChassis>("HoldChassis", ctx);
  f.registerNodeType<WaitForOperatorAck>("WaitForOperatorAck", ctx);
  f.registerNodeType<HandBackToOperator>("HandBackToOperator", ctx);
  f.registerNodeType<WaitForOperatorReset>("WaitForOperatorReset", ctx);
  f.registerNodeType<HomeIfNeeded>("HomeArmIfNeeded", HomeIfNeeded::armPorts(), ctx, true);
  f.registerNodeType<HomeIfNeeded>("HomeSteeringIfNeeded", HomeIfNeeded::steerPorts(), ctx, false);
}

}  // namespace greenhouse_bt
