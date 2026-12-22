// Nodes that talk to the perception gateway (mocks in Phase 2), the aligner, the shear, the base and the planning scene.
#include <algorithm>
#include <cctype>
#include <optional>

#include "behaviortree_cpp/action_node.h"
#include <cstdio>

#include "control_msgs/action/gripper_command.hpp"
#include "greenhouse_bt/acm_utils.hpp"
#include "greenhouse_bt/jaws.hpp"
#include "greenhouse_bt/nodes.hpp"
#include "greenhouse_bt/ros_nodes.hpp"
#include "greenhouse_interfaces/action/align_at_standoff.hpp"
#include "greenhouse_interfaces/action/drive_segment.hpp"
#include "greenhouse_interfaces/action/inspect_window.hpp"
#include "greenhouse_interfaces/srv/blacklist.hpp"
#include "greenhouse_interfaces/srv/capture_scan.hpp"
#include "greenhouse_interfaces/srv/next_target.hpp"
#include "greenhouse_interfaces/srv/refine_cut_point.hpp"
#include "greenhouse_interfaces/srv/requeue_blacklisted.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "std_srvs/srv/empty.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace greenhouse_bt
{
namespace
{
namespace gi = greenhouse_interfaces;

std::string lower(std::string s) {for (auto & c : s) {c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));} return s;}
std::string upper(std::string s) {for (auto & c : s) {c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));} return s;}

// ------------------------------------------------------------------------------------------------------------- next target
class HasInfectedLeaf : public RosServiceNode<gi::srv::NextTarget>
{
public:
  HasInfectedLeaf(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx, bool retry)
  : RosServiceNode(n, c, ctx, "/perception/next_target"), retry_(retry) {}
  static BT::PortsList infectedPorts()
  {
    return {BT::InputPort<std::string>("side", "LEFT or RIGHT"), BT::InputPort<int>("z_level", "height band index"),
      BT::OutputPort<std::string>("leaf", "id of the next actionable leaf; FAILURE when none is left")};
  }
  static BT::PortsList retryPorts()
  {
    return {BT::OutputPort<std::string>("leaf", "id of a blacklisted leaf not retried yet"),
      BT::OutputPort<std::string>("leaf_side", "LEFT or RIGHT of that leaf")};
  }
protected:
  bool buildRequest(Request & r) override
  {
    if (retry_) {
      r.side = "";       // any side: after RequeueBlacklisted the gateway offers the requeued leaves again
      r.z_level = -1;    // any band
    } else {
      std::string side;
      int z = 0;
      if (!getInput("side", side) || !getInput("z_level", z)) {return false;}
      r.side = lower(side);
      r.z_level = z;
    }
    r.band_height_m = static_cast<float>(ctx_->p.band_height_m);
    return true;
  }
  BT::NodeStatus handle(const Response & r) override
  {
    if (!r.found) {return BT::NodeStatus::FAILURE;}   // a normal answer: no leaf left
    setOutput("leaf", r.target.leaf_id);
    ctx_->rememberLeaf(r.target.leaf_id, r.target.coarse_cut, r.target.side);
    if (retry_) {setOutput("leaf_side", upper(r.target.side));}
    return BT::NodeStatus::SUCCESS;
  }
  // FAILURE means "no leaf left" to the tree, so a silent gateway must not look like that: the robot would report sick plants as done.
  void onNoAnswer(const std::string & why) override {ctx_->latch.raise("perception gateway silent (/perception/next_target: " + why + ")");}
  double timeoutS() const override {return std::max(ctx_->p.service_timeout_ms, ctx_->p.look_timeout_ms) / 1000.0;}   // camera mode: it may still be busy with a picture
private:
  bool retry_;
};

class RequeueBlacklisted : public RosServiceNode<gi::srv::RequeueBlacklisted>
{
public:
  RequeueBlacklisted(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : RosServiceNode(n, c, ctx, "/perception/requeue_blacklisted") {}
  static BT::PortsList providedPorts() {return {BT::OutputPort<int>("n_retry", "leaves marked for one more try; FAILURE when zero")};}
protected:
  bool buildRequest(Request & r) override {r.side = ""; return true;}
  BT::NodeStatus handle(const Response & r) override
  {
    setOutput("n_retry", static_cast<int>(r.n_requeued));
    return r.n_requeued > 0 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class ClearOctomap : public RosServiceNode<std_srvs::srv::Empty>
{
public:
  ClearOctomap(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : RosServiceNode(n, c, ctx, "/clear_octomap") {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("timeout_s", 2.0, "service answer budget")};}
protected:
  bool buildRequest(Request &) override {return true;}
  BT::NodeStatus handle(const Response &) override {ctx_->emit("octomap_cleared"); return BT::NodeStatus::SUCCESS;}
  double timeoutS() const override {double t = 2.0; getInput("timeout_s", t); return t;}
};

// student 2026-12-18: "add the camera check before each drive". The gateway answers only with a fresh picture (camera mode), so a dead
// program, a hung program and a dead camera all give FAILURE -> SafeStop, with the chassis still locked.
class PerceptionReady : public RosServiceNode<std_srvs::srv::Trigger>
{
public:
  PerceptionReady(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : RosServiceNode(n, c, ctx, "/perception/ready") {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("timeout_s", 8.0, "service answer budget (a fresh picture)")};}
protected:
  bool buildRequest(Request &) override {return true;}
  BT::NodeStatus handle(const Response & r) override
  {
    if (!r.success) {return fail("camera check before the drive failed: " + r.message);}
    ctx_->emit("perception_ready", r.message);
    return BT::NodeStatus::SUCCESS;
  }
  double timeoutS() const override {double t = 8.0; getInput("timeout_s", t); return t;}
};

// camera mode (step 6, design D1): one frame at the current scan view of (side, z_level); the gateway detects and fuses.
class CaptureScan : public RosServiceNode<gi::srv::CaptureScan>
{
public:
  CaptureScan(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : RosServiceNode(n, c, ctx, "/perception/capture_scan") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("side"), BT::InputPort<int>("z_level"), BT::InputPort<int>("index"),
      BT::InputPort<double>("timeout_s", 10.0, "service answer budget (frame + detection + fits)")};
  }
protected:
  bool buildRequest(Request & r) override
  {
    return getInput("side", r.side) && getInput("z_level", r.z_level) && getInput("index", r.index);
  }
  BT::NodeStatus handle(const Response & r) override
  {
    ctx_->emit("scan_captured", r.message);
    return r.success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
  double timeoutS() const override {double t = 10.0; getInput("timeout_s", t); return t;}
};

// fire and forget (a lost call is logged, the loop moves on)
class BlacklistTarget : public BT::SyncActionNode
{
public:
  BlacklistTarget(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : BT::SyncActionNode(n, c), ctx_(ctx), call_(ctx->makeCall<gi::srv::Blacklist>("/perception/blacklist")) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("leaf"), BT::InputPort<std::string>("reason")};}
  BT::NodeStatus tick() override
  {
    auto req = std::make_shared<gi::srv::Blacklist::Request>();
    getInput("leaf", req->leaf_id);
    getInput("reason", req->reason);
    if (!call_.serviceReady()) {
      RCLCPP_WARN(ctx_->node->get_logger(), "BlacklistTarget: gateway not available, leaf %s not blacklisted", req->leaf_id.c_str());
    } else {
      call_.send(req);
    }
    ctx_->emit("blacklist", req->leaf_id + ": " + req->reason);
    return BT::NodeStatus::SUCCESS;
  }
private:
  CtxPtr ctx_;
  AsyncCall<gi::srv::Blacklist> call_;
};

// ------------------------------------------------------------------------------------------------------------- refine cut point
class RefineService : public RosServiceNode<gi::srv::RefineCutPoint>
{
public:
  enum class Kind { Confirm, Verify };
  RefineService(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx, Kind k)
  : RosServiceNode(n, c, ctx, "/perception/refine_cut_point"), kind_(k) {}
  static BT::PortsList confirmPorts()
  {
    return {BT::InputPort<std::string>("leaf"), BT::InputPort<std::string>("mode", "closeup", "closeup or backup (S2 modes 0, 1)"),
      BT::OutputPort<CutPlan>("cut_plan", "refined cut point, direction, pre-cut pose, pitch, IK branch")};
  }
  static BT::PortsList verifyPorts() {return {BT::InputPort<std::string>("leaf")};}
protected:
  bool buildRequest(Request & r) override
  {
    if (!getInput("leaf", leaf_)) {return false;}
    r.leaf_id = leaf_;
    if (!ctx_->leafPose(leaf_, r.coarse_cut)) {
      RCLCPP_WARN(ctx_->node->get_logger(), "%s: no coarse cut point stored for leaf %s", name().c_str(), leaf_.c_str());
      return false;
    }
    if (kind_ == Kind::Verify) {
      r.mode = gi::srv::RefineCutPoint::Request::VERIFY_DETACHED;
      ctx_->emit("verify_start", leaf_);
    } else {
      std::string m = "closeup";
      getInput("mode", m);
      r.mode = (lower(m) == "backup") ? gi::srv::RefineCutPoint::Request::BACKUP : gi::srv::RefineCutPoint::Request::CLOSEUP;
    }
    r.timeout_s = 1.5f;
    return true;
  }
  BT::NodeStatus handle(const Response & r) override
  {
    if (kind_ == Kind::Verify) {
      ctx_->emit("verify_end", leaf_);
      if (r.success && r.detached) {return BT::NodeStatus::SUCCESS;}
      return fail("leaf " + leaf_ + " not confirmed detached (reason " + std::to_string(r.reason) + ")");
    }
    ctx_->emit("look_done", leaf_);
    if (!r.success) {return fail("no confirmed cut point for " + leaf_ + " (reason " + std::to_string(r.reason) + ": " + r.message + ")");}
    CutPlan p;
    p.leaf_id = leaf_;
    p.cut_point = r.cut_point;
    p.pitch = ctx_->p.cut_pitch_rad;
    p.ik_branch = -1;
    p.valid = true;
    setOutput("cut_plan", p);
    return BT::NodeStatus::SUCCESS;
  }
  double timeoutS() const override {return ctx_->p.refine_timeout_s;}
private:
  Kind kind_;
  std::string leaf_;
};

// ------------------------------------------------------------------------------------------------------------- inspect window
class InspectWindow : public RosActionNode<gi::action::InspectWindow>
{
public:
  InspectWindow(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : RosActionNode(n, c, ctx, "/perception/inspect_window") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("side"), BT::InputPort<int>("z_level"), BT::InputPort<int>("k_frames", 5, "frames used"),
      BT::InputPort<int>("min_hits", 3, "N of K consensus"), BT::InputPort<double>("timeout_s", 3.0, "ASSUMED"),
      BT::OutputPort<int>("n_confirmed")};
  }
protected:
  bool buildGoal(Goal & g) override
  {
    std::string side;
    int z = 0, k = 5, hits = 3;
    double to = 3.0;
    if (!getInput("side", side) || !getInput("z_level", z)) {return false;}
    getInput("k_frames", k);
    getInput("min_hits", hits);
    getInput("timeout_s", to);
    g.side = lower(side);
    g.z_level = z;
    g.k_frames = static_cast<uint8_t>(k);
    g.min_hits = static_cast<uint8_t>(hits);
    g.timeout_s = static_cast<float>(to);
    return true;
  }
  BT::NodeStatus mapResult(const Wrapped & w) override
  {
    if (w.code != rclcpp_action::ResultCode::SUCCEEDED || !w.result->success) {ctx_->emit("node_failure", name() + ": no inspection result"); return BT::NodeStatus::FAILURE;}
    setOutput("n_confirmed", static_cast<int>(w.result->n_confirmed));
    return BT::NodeStatus::SUCCESS;
  }
  double goalTimeoutS() const override {double t = 3.0; getInput("timeout_s", t); return t + 2.0;}
};

// ------------------------------------------------------------------------------------------------------------- shear
class ActuateShear : public RosActionNode<control_msgs::action::GripperCommand>
{
public:
  ActuateShear(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : RosActionNode(n, c, ctx, ctx->p.blade_action) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("cut_timeout_s", 3.0, "mission.yaml cut.cut_timeout"),
      BT::OutputPort<std::string>("load", "cut | empty | unknown: from the closing time (amendment 30)")};}
protected:
  bool buildGoal(Goal & g) override
  {
    g.command.position = ctx_->p.shear_closed_rad;
    g.command.max_effort = ctx_->p.shear_effort;
    seq_ = ctx_->jaws->commanded(true);
    t_close_ = ctx_->node->now();
    ctx_->emit("shear_close_cmd");
    return true;
  }
  // allow_stalling: the action SUCCEEDS on a stall with reached_goal=false, stalled=true: read the result, not the status.
  // Stalled = the jaws stopped before they were closed: the stalk is still between them, nothing was cut. After every end without "reached"
  // (stall, abort, timeout, halt) the jaws stay "may hold": the next arm motion opens them first (jaws.hpp).
  BT::NodeStatus mapResult(const Wrapped & w) override
  {
    if (w.code == rclcpp_action::ResultCode::SUCCEEDED && w.result->reached_goal) {
      ctx_->jaws->confirmed(seq_, Jaws::Closed);
      ctx_->emit("jaws_through", "reached");
      // How long it took tells whether something was between the jaws. It does not tell whether that was the right stalk.
      const double s = (ctx_->node->now() - t_close_).seconds(), lim = ctx_->p.shear_empty_close_s;
      const std::string load = lim <= 0.0 ? "unknown" : (s < lim ? "empty" : "cut");
      setOutput("load", load);
      char b[48];
      std::snprintf(b, sizeof(b), "%s %.2f s", load.c_str(), s);
      ctx_->emit("shear_load", b);
      return BT::NodeStatus::SUCCESS;
    }
    if (w.code == rclcpp_action::ResultCode::SUCCEEDED && w.result->stalled) {
      ctx_->emit("shear_jammed", "stopped at " + std::to_string(w.result->position) + " rad");
    }
    ctx_->emit("node_failure", name() + ": the shear did not close (goal status " + std::to_string(static_cast<int>(w.code)) + ")");
    return BT::NodeStatus::FAILURE;
  }
  double goalTimeoutS() const override {double t = 3.0; getInput("cut_timeout_s", t); return t;}
private:
  std::uint64_t seq_ = 0;
  rclcpp::Time t_close_;
};

// After the straight retract: FAILURE only when the shear is known to have closed on nothing, so the leaf still hangs and no look is needed.
class ShearNotEmpty : public BT::ConditionNode
{
public:
  ShearNotEmpty(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : BT::ConditionNode(n, c), ctx_(std::move(ctx)) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("load", "unknown", "from ActuateShear")};}
  BT::NodeStatus tick() override
  {
    std::string load = "unknown";
    getInput("load", load);
    if (load != "empty") {return BT::NodeStatus::SUCCESS;}
    ctx_->emit("node_failure", name() + ": the shear closed on nothing, the leaf is not cut");
    return BT::NodeStatus::FAILURE;
  }
private:
  CtxPtr ctx_;
};

// ------------------------------------------------------------------------------------------------------------- base
class DriveSegment : public RosActionNode<gi::action::DriveSegment>
{
public:
  DriveSegment(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx) : RosActionNode(n, c, ctx, "/row_drive/drive_segment") {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("distance_m", "station_spacing"), BT::InputPort<double>("max_speed_mps", 0.20, "mission.yaml drive.v_max"),
      BT::InputPort<double>("timeout_s", 120.0, "mission.yaml drive.timeout_s")};
  }
protected:
  bool buildGoal(Goal & g) override
  {
    double d = 0.0, v = 0.2, t = 120.0;
    if (!getInput("distance_m", d)) {return false;}
    getInput("max_speed_mps", v);
    getInput("timeout_s", t);
    g.distance_m = static_cast<float>(d);
    g.max_speed_mps = static_cast<float>(v);
    g.timeout_s = static_cast<float>(t);
    ctx_->emit("drive_start");
    return true;
  }
  BT::NodeStatus mapResult(const Wrapped & w) override
  {
    return (w.code == rclcpp_action::ResultCode::SUCCEEDED && w.result->success) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
  double goalTimeoutS() const override {double t = 120.0; getInput("timeout_s", t); return t + 5.0;}
};

// ------------------------------------------------------------------------------------------------------------- aligner (Servo)
class RefineTargetAtStandoff : public RosActionNode<gi::action::AlignAtStandoff>
{
public:
  RefineTargetAtStandoff(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : RosActionNode(n, c, ctx, "/standoff_aligner/align"),
    pause_(ctx->makeCall<std_srvs::srv::Trigger>(ctx->p.servo_pause_service)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::BidirectionalPort<CutPlan>("cut_plan", "refined in place"),
      BT::InputPort<double>("tol_mm", 1.2, "exit_tolerance_m of the goal (student decision 6)"),
      BT::InputPort<double>("timeout_s", 2.0, "AlignAtStandoff goal timeout (S)"),
      BT::InputPort<int>("n_frames", 4, "consecutive fresh frames inside the tolerance (student decision 6)"),
      BT::InputPort<double>("max_correction_mm", 6.0, "max_total_correction_m of the goal (S)")};
  }
protected:
  BT::NodeStatus preflight() override
  {
    if (token_ == 0) {
      auto g = ctx_->arm.acquireServo();
      if (!g.ok) {
        if (g.retry && waitedMs() < ctx_->p.cancel_wait_ms) {return BT::NodeStatus::RUNNING;}
        ctx_->latch.raise(g.why);
        return BT::NodeStatus::FAILURE;
      }
      token_ = g.token;
      ctx_->emit("align_start");
    }
    return BT::NodeStatus::SUCCESS;
  }
  bool buildGoal(Goal & g) override
  {
    plan_ = CutPlan();
    if (!getInput("cut_plan", plan_) || !plan_.valid) {return false;}
    double tol = 1.2, to = 2.0, mc = 6.0;
    int nf = 4;
    getInput("tol_mm", tol);
    getInput("timeout_s", to);
    getInput("n_frames", nf);
    getInput("max_correction_mm", mc);
    g.cut_point = plan_.cut_point;
    g.exit_tolerance_m = static_cast<float>(tol / 1000.0);
    g.n_frames = static_cast<uint8_t>(nf);
    g.timeout_s = static_cast<float>(to);
    g.max_total_correction_m = static_cast<float>(mc / 1000.0);
    return true;
  }
  BT::NodeStatus mapResult(const Wrapped & w) override
  {
    if (w.code == rclcpp_action::ResultCode::SUCCEEDED && w.result->servo_stopped) {return decide(w);}
    // the server did not confirm that Servo is stopped: stop it here and wait for the answer before the arm is Idle again
    if (!pause_sent_) {
      pause_.send(std::make_shared<std_srvs::srv::Trigger::Request>());
      pause_sent_ = true;
      t_pause_ = SteadyClock::now();
      return BT::NodeStatus::RUNNING;
    }
    if (pause_.done()) {
      auto r = pause_.response();
      if (r && r->success) {return decide(w);}
      ctx_->latch.raise("pause_servo refused after the aligner result");
      return decide(w);
    }
    if (std::chrono::duration<double>(SteadyClock::now() - t_pause_).count() > 1.0) {
      ctx_->latch.raise("pause_servo not answered after the aligner result");
      return decide(w);
    }
    return BT::NodeStatus::RUNNING;
  }
  double goalTimeoutS() const override {double t = 2.0; getInput("timeout_s", t); return t + 8.0;}   // margin: the move before the check and, with accept_unseen, one more correction after it
  void onHaltedExtra(bool sent) override
  {
    // cancel is already requested; the server pauses Servo before it answers. We also pause it ourselves (a message, no motion).
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    pause_.send(req);
    if (token_ != 0) {
      if (sent) {ctx_->arm.markCancelling(token_);} else {ctx_->arm.release(token_);}
    }
    token_ = 0;
    pause_sent_ = false;
    waiting_ = false;
  }
  void onGoalTimeout() override {pause_.send(std::make_shared<std_srvs::srv::Trigger::Request>()); ctx_->arm.markCancelling(token_); token_ = 0;}   // as in a halt
  void onFinished(BT::NodeStatus) override
  {
    if (token_ != 0) {ctx_->arm.release(token_);}
    token_ = 0;
    pause_sent_ = false;
    waiting_ = false;
  }
  std::function<void()> terminalHook() override
  {
    auto ctx = ctx_;
    const auto tok = token_;
    // only the halt path (Cancelling) is released here; the normal path is released by onFinished after the Servo-stopped check
    return [ctx, tok]() {if (ctx->arm.state() == ArmState::Cancelling) {ctx->arm.release(tok);}};
  }
private:
  BT::NodeStatus decide(const Wrapped & w)
  {
    // "unseen" = aligned on the close-up's cut point only (the stalk was hidden at the pre-cut pose); the report counts these cuts separately
    const bool unseen = w.code == rclcpp_action::ResultCode::SUCCEEDED && w.result->aligned && w.result->message.rfind("unseen", 0) == 0;
    ctx_->emit("align_end", unseen ? "unseen" : "");
    if (w.code == rclcpp_action::ResultCode::SUCCEEDED && w.result->aligned) {
      plan_.cut_point = w.result->final_cut_point;
      setOutput("cut_plan", plan_);
      return BT::NodeStatus::SUCCESS;
    }
    const int reason = (w.code == rclcpp_action::ResultCode::SUCCEEDED) ? static_cast<int>(w.result->reason) : -1;
    RCLCPP_WARN(ctx_->node->get_logger(), "RefineTargetAtStandoff failed: reason %d", reason);
    ctx_->emit("node_failure", "RefineTargetAtStandoff: reason " + std::to_string(reason));
    return BT::NodeStatus::FAILURE;
  }
  int waitedMs()
  {
    if (!waiting_) {waiting_ = true; t_wait_ = SteadyClock::now();}
    return static_cast<int>(std::chrono::duration<double, std::milli>(SteadyClock::now() - t_wait_).count());
  }
  AsyncCall<std_srvs::srv::Trigger> pause_;
  std::uint64_t token_ = 0;
  CutPlan plan_;
  bool pause_sent_ = false;
  bool waiting_ = false;
  SteadyClock::time_point t_pause_, t_wait_;
};

// ------------------------------------------------------------------------------------------------------------- ACM check
// "Verify at Station start and in SafeStop that no <octomap> entry is true (re-apply + log fault)" (board O3).
class VerifyAcmClosed : public BT::StatefulActionNode
{
public:
  using Apply = moveit_msgs::srv::ApplyPlanningScene;
  using Get = moveit_msgs::srv::GetPlanningScene;
  VerifyAcmClosed(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : BT::StatefulActionNode(n, c), ctx_(ctx), get_(ctx->makeCall<Get>("/get_planning_scene")), apply_(ctx->makeCall<Apply>("/apply_planning_scene")) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("timeout_s", 2.0, "service answer budget")};}
  BT::NodeStatus onStart() override
  {
    stage_ = 0;
    t0_ = SteadyClock::now();
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    double to = 2.0;
    getInput("timeout_s", to);
    if (std::chrono::duration<double>(SteadyClock::now() - t0_).count() > to) {
      get_.forget();
      apply_.forget();
      ctx_->latch.raise("VerifyAcmClosed: planning scene service did not answer");
      return BT::NodeStatus::FAILURE;
    }
    if (stage_ == 0) {
      if (!get_.serviceReady() || !apply_.serviceReady()) {return BT::NodeStatus::RUNNING;}
      auto req = std::make_shared<Get::Request>();
      req->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
      get_.send(req);
      stage_ = 1;
      return BT::NodeStatus::RUNNING;
    }
    if (stage_ == 1) {
      if (!get_.done()) {return BT::NodeStatus::RUNNING;}
      auto r = get_.response();
      if (!r) {return BT::NodeStatus::FAILURE;}
      auto bad = allowedAgainst(r->scene.allowed_collision_matrix, kOctomapName);
      if (bad.empty()) {ctx_->emit("acm_closed_ok"); return BT::NodeStatus::SUCCESS;}
      std::string list;
      for (const auto & b : bad) {list += b + " ";}
      ctx_->notify("FAULT: ACM entry <octomap> is open for: " + list + "(re-applying the closed matrix)");
      ctx_->emit("acm_fault", list);
      auto acm = r->scene.allowed_collision_matrix;
      clearAllowed(acm, kOctomapName);
      auto ap = std::make_shared<Apply::Request>();
      ap->scene.is_diff = true;
      ap->scene.allowed_collision_matrix = acm;
      apply_.send(ap);
      stage_ = 2;
      return BT::NodeStatus::RUNNING;
    }
    if (!apply_.done()) {return BT::NodeStatus::RUNNING;}
    auto r = apply_.response();
    if (r && r->success) {return BT::NodeStatus::SUCCESS;}   // the fault was logged above; the matrix is closed again
    ctx_->latch.raise("VerifyAcmClosed: could not re-close the octomap ACM entry");
    return BT::NodeStatus::FAILURE;
  }
  void onHalted() override {HaltScope hs; get_.forget(); apply_.forget();}
private:
  CtxPtr ctx_;
  AsyncCall<Get> get_;
  AsyncCall<Apply> apply_;
  int stage_ = 0;
  SteadyClock::time_point t0_;
};

}  // namespace

void registerPerceptionNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx)
{
  f.registerNodeType<HasInfectedLeaf>("HasInfectedLeaf", HasInfectedLeaf::infectedPorts(), ctx, false);
  f.registerNodeType<HasInfectedLeaf>("HasRetryLeaf", HasInfectedLeaf::retryPorts(), ctx, true);
  f.registerNodeType<RequeueBlacklisted>("RequeueBlacklisted", ctx);
  f.registerNodeType<ClearOctomap>("ClearOctomap", ctx);
  f.registerNodeType<PerceptionReady>("PerceptionReady", ctx);
  f.registerNodeType<CaptureScan>("CaptureScan", ctx);
  f.registerNodeType<BlacklistTarget>("BlacklistTarget", ctx);
  f.registerNodeType<RefineService>("CloseUpConfirm", RefineService::confirmPorts(), ctx, RefineService::Kind::Confirm);
  f.registerNodeType<RefineService>("VerifyDetached", RefineService::verifyPorts(), ctx, RefineService::Kind::Verify);
  f.registerNodeType<InspectWindow>("InspectWindow", ctx);
  f.registerNodeType<ActuateShear>("ActuateShear", ctx);
  f.registerNodeType<ShearNotEmpty>("ShearNotEmpty", ctx);
  f.registerNodeType<DriveSegment>("DriveSegment", ctx);
  f.registerNodeType<RefineTargetAtStandoff>("RefineTargetAtStandoff", ctx);
  f.registerNodeType<VerifyAcmClosed>("VerifyAcmClosed", ctx);
}

}  // namespace greenhouse_bt
