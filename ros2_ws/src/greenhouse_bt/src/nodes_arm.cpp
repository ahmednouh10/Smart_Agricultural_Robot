// Arm motion nodes. ALL arm motion goes through /arm_commander/move_arm (MoveArm action, agent M). Before every goal this node
//  1. takes the arm-ownership token (one commander of arm_controller at a time),
//  2. calls /servo_node/pause_servo and waits for the answer (Humble: stop_servo == pause_servo; student rule 2: before EVERY MoveArm),
//  3. only then sends the goal.
// onHalted: cancel request only, ownership -> Cancelling, nothing is started (rule 3).
#include <algorithm>
#include <cctype>

#include "behaviortree_cpp/action_node.h"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "greenhouse_bt/jaws.hpp"
#include "greenhouse_bt/nodes.hpp"
#include "greenhouse_bt/ros_nodes.hpp"
#include "greenhouse_interfaces/action/move_arm.hpp"
#include "greenhouse_interfaces/srv/get_look_pose.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace greenhouse_bt
{
namespace
{
namespace gi = greenhouse_interfaces;
using MoveArm = gi::action::MoveArm;
using Trigger = std_srvs::srv::Trigger;
using Fjt = control_msgs::action::FollowJointTrajectory;
using Gripper = control_msgs::action::GripperCommand;

std::string upper(std::string s) {for (auto & c : s) {c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));} return s;}

enum class Kind
{
  OrientArmToRow, MoveToLevel, StepUp, StepDown, StowArm, MoveToLookPose, MoveToBackupView, MoveToPreCut, CartesianApproach,
  LinearRetract, RetractToSafe, RecoverRetract,
  MoveToScanView   // camera mode (step 6, design D1): scan view <index> of (side, z_level) from the gateway; FAILURE = no more views
};

class ArmMoveNode : public RosActionNode<MoveArm>
{
public:
  ArmMoveNode(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx, Kind k)
  : RosActionNode(n, c, ctx, ctx->p.move_arm_action), kind_(k),
    pause_(ctx->makeCall<Trigger>(ctx->p.servo_pause_service)),
    look_(ctx->makeCall<gi::srv::GetLookPose>("/perception/get_look_pose")) {}

  static BT::PortsList portsFor(Kind k)
  {
    switch (k) {
      case Kind::OrientArmToRow: case Kind::RetractToSafe: case Kind::RecoverRetract:
        return {BT::InputPort<std::string>("side")};
      case Kind::MoveToLevel:
        return {BT::InputPort<std::string>("side"), BT::InputPort<int>("z_level")};
      case Kind::StepUp:
        return {BT::InputPort<std::string>("side"), BT::BidirectionalPort<int>("z_level", "incremented; clamped at z_max")};
      case Kind::StepDown:
        return {BT::InputPort<std::string>("side"), BT::BidirectionalPort<int>("z_level", "decremented; clamped at band 0 (z_start)")};
      case Kind::StowArm:
        return {};
      case Kind::MoveToLookPose:
        return {BT::InputPort<std::string>("leaf"), BT::InputPort<bool>("after_cut", false, "true: back to the view that showed the stalk, to see whether it is gone")};
      case Kind::MoveToBackupView:
        return {BT::InputPort<std::string>("leaf")};
      case Kind::MoveToPreCut:
        return {BT::InputPort<CutPlan>("cut_plan"), BT::InputPort<std::string>("tool", "tcp", "tool frame (the transform is done inside the arm commander)")};
      case Kind::CartesianApproach:
        return {BT::InputPort<CutPlan>("cut_plan"), BT::InputPort<double>("length_mm", 30.0, "straight stroke length"),
          BT::InputPort<std::string>("tool", "tcp", "tool frame")};
      case Kind::LinearRetract:
        return {BT::InputPort<double>("length_mm", 30.0, "straight stroke length")};
      case Kind::MoveToScanView:
        return {BT::InputPort<std::string>("side"), BT::InputPort<int>("z_level"), BT::InputPort<int>("index", "scan view index")};
    }
    return {};
  }

protected:
  BT::NodeStatus preflight() override
  {
    // ---- homing gate (student rule 4 / pass rule B5): no arm goal while the arm needs homing or its position is not valid
    if (!homing_checked_) {
      bool nh = false;
      if (!config().blackboard->get("@needs_homing", nh)) {nh = false;}
      greenhouse_interfaces::msg::SafetyStatus s;
      double age = 0.0;
      const bool fresh = ctx_->safety.get(s, age) && age < ctx_->p.safety_max_age_ms;
      if ((nh || !fresh || !s.position_valid_arm) && ctx_->p.sim_safety_bypass) {
        RCLCPP_WARN(ctx_->node->get_logger(), "%s: SAFETY GUARD BYPASSED (sim_safety_bypass): homing gate", name().c_str());
      } else if (nh || !fresh || !s.position_valid_arm) {
        const std::string why = nh ? "needs_homing is set" : (!fresh ? "no fresh /safety/status" : "position_valid_arm is false");
        RCLCPP_ERROR(ctx_->node->get_logger(), "%s: arm motion refused: %s", name().c_str(), why.c_str());
        ctx_->emit("node_failure", name() + ": arm motion refused: " + why);
        if (nh || fresh) {ctx_->latch.raise("arm motion requested before homing: " + why);}
        return BT::NodeStatus::FAILURE;
      }
      homing_checked_ = true;
    }
    // ---- 0. look pose from the gateway (joint goal)
    if (kind_ == Kind::MoveToLookPose || kind_ == Kind::MoveToBackupView || kind_ == Kind::MoveToScanView) {
      if (!look_done_) {
        if (!look_sent_) {
          if (!look_.serviceReady()) {return timedOut() ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;}
          auto req = std::make_shared<gi::srv::GetLookPose::Request>();
          if (kind_ == Kind::MoveToScanView) {
            std::string side;
            int z = 0, k = 0;
            if (!getInput("side", side) || !getInput("z_level", z) || !getInput("index", k)) {return BT::NodeStatus::FAILURE;}
            req->leaf_id = side + ":" + std::to_string(z) + ":" + std::to_string(k);
            req->mode = gi::srv::GetLookPose::Request::SCAN;
          } else {
            getInput("leaf", req->leaf_id);
            bool after_cut = false;
            if (kind_ == Kind::MoveToLookPose) {getInput("after_cut", after_cut);}
            req->mode = kind_ == Kind::MoveToBackupView ? gi::srv::GetLookPose::Request::BACKUP :
              after_cut ? gi::srv::GetLookPose::Request::CHECK_CUT : gi::srv::GetLookPose::Request::PRIMARY;
          }
          look_.send(req);
          look_sent_ = true;
          mark();
        }
        if (!look_.done()) {return timedOut(ctx_->p.look_timeout_ms) ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;}
        auto r = look_.response();
        if (!r || !r->success) {return BT::NodeStatus::FAILURE;}
        look_joints_ = r->joint_goal;
        look_done_ = true;
        clearMark();
      }
    }
    // ---- 1. RecoverRetract refuses to move when the system is unhealthy (it is the only retract after a halt)
    if (kind_ == Kind::RecoverRetract && !health_checked_) {
      std::string why;
      if (!ctx_->systemHealthy(ctx_->p.safety_max_age_ms, why)) {return BT::NodeStatus::FAILURE;}
      health_checked_ = true;
    }
    // ---- 2. arm ownership
    if (token_ == 0) {
      auto g = ctx_->arm.acquirePlanned();
      if (!g.ok) {
        if (g.retry) {
          mark();
          if (!timedOut(ctx_->p.cancel_wait_ms)) {return BT::NodeStatus::RUNNING;}
        }
        ctx_->latch.raise(g.why);   // ownership violation = programming error: ends in SafeStop
        return BT::NodeStatus::FAILURE;
      }
      token_ = g.token;
      clearMark();
    }
    // ---- 3. pause Servo and wait for the answer
    if (ctx_->p.servo_required && !pause_ok_) {
      if (!pause_sent_) {
        if (!pause_.serviceReady()) {return timedOut() ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;}
        pause_.send(std::make_shared<Trigger::Request>());
        pause_sent_ = true;
        mark();
      }
      if (!pause_.done()) {return timedOut(ctx_->p.service_timeout_ms) ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;}
      auto r = pause_.response();
      if (!r || !r->success) {return BT::NodeStatus::FAILURE;}
      pause_ok_ = true;
      clearMark();
    }
    // ---- 4. never move while the jaws may hold the plant; the approach needs them open
    if (const auto js = jaws_.step(ctx_, kind_ == Kind::CartesianApproach, name()); js != BT::NodeStatus::SUCCESS) {return js;}
    ctx_->emit("servo_paused", name());
    return BT::NodeStatus::SUCCESS;
  }

  bool buildGoal(Goal & g) override
  {
    g.collision_check = true;
    g.timeout_s = 15.0f;
    switch (kind_) {
      case Kind::OrientArmToRow: return safePose(g, ctx_->p.z_start);
      case Kind::MoveToLevel: {
          int z = 0;
          if (!getInput("z_level", z)) {return false;}
          new_level_ = z;
          return safePose(g, levelLift(z));
        }
      case Kind::StepUp: {
          int z = 0;
          if (!getInput("z_level", z)) {return false;}
          new_level_ = z + 1;
          return safePose(g, levelLift(z + 1));
        }
      case Kind::StepDown: {   // student decision 2026-12-06: bands are scanned top -> bottom (an upper leaf is cut before the one below it)
          int z = 0;
          if (!getInput("z_level", z)) {return false;}
          new_level_ = std::max(0, z - 1);
          return safePose(g, levelLift(new_level_));
        }
      case Kind::RetractToSafe: case Kind::RecoverRetract:
        g.view_tolerance = true;
        return safePose(g, ctx_->current_lift_m.load());
      case Kind::StowArm:
        g.mode = MoveArm::Goal::NAMED;
        g.named_target = "stow";
        return true;
      case Kind::MoveToLookPose: case Kind::MoveToBackupView: case Kind::MoveToScanView:
        g.mode = MoveArm::Goal::JOINTS;
        g.joint_goal = look_joints_;
        g.view_tolerance = true;
        return !look_joints_.empty();
      case Kind::MoveToPreCut: {
          CutPlan plan;
          if (!getInput("cut_plan", plan) || !plan.valid) {return false;}
          g.mode = MoveArm::Goal::POSE;
          g.tcp_position = preCutPoint(plan, ctx_->p.precut_standoff_m);
          g.pitch = plan.pitch;
          g.ik_branch = static_cast<int8_t>(plan.ik_branch);
          openShear(ctx_);   // open the shear while the arm moves (mission.py); CartesianApproach checks that it is open
          return true;
        }
      case Kind::CartesianApproach: case Kind::LinearRetract: {
          double mm = 30.0;
          getInput("length_mm", mm);
          g.mode = MoveArm::Goal::LINE;
          g.line_length_m = (kind_ == Kind::CartesianApproach ? 1.0 : -1.0) * mm / 1000.0;
          if (kind_ == Kind::LinearRetract && ctx_->p.transit_prefetch && !ctx_->current_side.empty()) {
            // CANDIDATE (amendment 6, speed-up B): the next arm goal of CutLeaf is RetractToSafe = the safe pose of this side at the
            // current lift; announce it so move_arm_server can plan it while this retract runs (it re-checks the path before use)
            Goal pg;
            pg.collision_check = true;
            pg.timeout_s = 15.0f;
            safePoseFor(pg, ctx_->current_side, ctx_->current_lift_m.load());
            ctx_->prefetch(pg);
          }
          return true;
        }
    }
    return false;
  }

  BT::NodeStatus mapResult(const Wrapped & w) override
  {
    if (w.code != rclcpp_action::ResultCode::SUCCEEDED || !w.result->success) {
      // Phase 3 fix (live run p3a_try9): an ABORTED goal still carries move_arm_server's result (error code + reason): keep it,
      // and hand it to SafeStop's NotifyFault through @fault_reason (it printed "FAULT: ." before)
      std::string msg = "goal not succeeded";
      if (w.result) {
        msg = "MoveArm error " + std::to_string(w.result->error_code) + ": " + w.result->message;
      }
      if (w.code != rclcpp_action::ResultCode::SUCCEEDED) {msg += " (goal status " + std::to_string(static_cast<int>(w.code)) + ")";}
      RCLCPP_WARN(ctx_->node->get_logger(), "%s: %s", name().c_str(), msg.c_str());
      ctx_->emit("node_failure", name() + ": " + msg);
      if (kind_ == Kind::MoveToScanView && w.code == rclcpp_action::ResultCode::ABORTED && w.result) {
        // one view that cannot be reached must not end the scan of the whole band (FAILURE = no more views; live run cam_smoke10).
        // CaptureScan then takes a picture from where the arm is: the gateway uses the measured pose, so it is still a valid picture.
        ctx_->emit("scan_view_skipped", msg);
        view_skipped_ = true;
        return BT::NodeStatus::SUCCESS;
      }
      config().blackboard->set<std::string>("@fault_reason", name() + ": " + msg);
      return BT::NodeStatus::FAILURE;
    }
    ctx_->emit("arm_motion_done", name() + " " + w.result->method);
    return BT::NodeStatus::SUCCESS;
  }
  double goalTimeoutS() const override {return ctx_->p.arm_goal_timeout_s;}
  void onGoalTimeout() override {ctx_->arm.markCancelling(token_); token_ = 0;}   // terminalHook frees the arm when the goal has really ended

  void onHaltedExtra(bool sent) override
  {
    look_.forget();
    pause_.forget();
    if (token_ != 0) {
      if (sent) {ctx_->arm.markCancelling(token_);} else {ctx_->arm.release(token_);}
    }
    resetState();
  }

  void onFinished(BT::NodeStatus s) override
  {
    if (token_ != 0) {ctx_->arm.release(token_);}
    if (s == BT::NodeStatus::SUCCESS) {
      switch (kind_) {
        case Kind::MoveToPreCut: ctx_->arm.setAtPreCut(true); break;   // after release: Servo may now be granted
        case Kind::MoveToLevel: case Kind::StepUp: case Kind::StepDown: ctx_->current_lift_m = levelLift(new_level_); break;
        case Kind::OrientArmToRow: ctx_->current_lift_m = ctx_->p.z_start; ctx_->emit("StationReady"); break;
        case Kind::MoveToLookPose: case Kind::MoveToBackupView: ctx_->emit("look_arrived"); break;
        case Kind::MoveToScanView: if (!view_skipped_) {ctx_->emit("scan_view_arrived");} break;
        case Kind::RetractToSafe: case Kind::RecoverRetract: openShear(ctx_); break;
        default: break;
      }
      if (kind_ == Kind::StepUp || kind_ == Kind::StepDown) {setOutput("z_level", new_level_);}
    } else if (kind_ == Kind::RecoverRetract) {
      ctx_->latch.raise("RecoverRetract failed: the arm could not be retracted");   // an arm that cannot retract = SafeStop
    }
    resetState();
  }

  std::function<void()> terminalHook() override
  {
    auto ctx = ctx_;
    const auto tok = token_;
    return [ctx, tok]() {ctx->arm.release(tok);};   // also after a halt: Cancelling -> Idle when the cancelled result arrives
  }

private:
  double levelLift(int level) const
  {
    return std::min(ctx_->p.z_start + level * ctx_->p.band_height_m, ctx_->p.z_max);
  }
  bool safePose(Goal & g, double lift)
  {
    std::string side;
    if (!getInput("side", side)) {return false;}
    ctx_->current_side = side;
    safePoseFor(g, side, lift);
    return true;
  }
  void safePoseFor(Goal & g, const std::string & side, double lift)
  {
    const double sg = (upper(side) == "LEFT") ? 1.0 : -1.0;
    g.mode = MoveArm::Goal::POSE;
    g.tcp_position.header.frame_id = "base_link";
    g.tcp_position.point.x = ctx_->p.safe_x;
    g.tcp_position.point.y = sg * ctx_->p.safe_y;
    g.tcp_position.point.z = ctx_->p.tcp_z_at_lift0 + lift;
    g.pitch = ctx_->p.safe_pitch_rad;
    g.ik_branch = -1;
  }
  void mark() {if (!marked_) {marked_ = true; t_mark_ = SteadyClock::now();}}
  void clearMark() {marked_ = false;}
  bool timedOut(int ms = -1)
  {
    mark();
    if (ms < 0) {ms = ctx_->p.server_wait_ms;}
    return std::chrono::duration<double, std::milli>(SteadyClock::now() - t_mark_).count() > ms;
  }
  void resetState()
  {
    token_ = 0;
    pause_sent_ = pause_ok_ = look_sent_ = look_done_ = health_checked_ = homing_checked_ = marked_ = false;
    look_joints_.clear();
    view_skipped_ = false;
    jaws_.reset();
  }

  Kind kind_;
  AsyncCall<Trigger> pause_;
  AsyncCall<gi::srv::GetLookPose> look_;
  JawOpener jaws_;
  std::uint64_t token_ = 0;
  bool view_skipped_ = false;       // scan view given up after a failed arm motion
  bool pause_sent_ = false, pause_ok_ = false, look_sent_ = false, look_done_ = false, health_checked_ = false, homing_checked_ = false, marked_ = false;
  SteadyClock::time_point t_mark_;
  std::vector<double> look_joints_;
  int new_level_ = 0;
};

// ---------------------------------------------------------------------------------------------------------------- SafeStop
// Cancel ALL goals on the arm_controller FollowJointTrajectory action and on /arm_commander/move_arm (any client's goal), pause Servo,
// set the arm to Halted and needs_homing, then confirm BY STATE (not by "the call returned"):
//  (a) the action status topics show no ACCEPTED / EXECUTING / CANCELING goal,
//  (b) pause_servo answered success and no message on /arm_controller/joint_trajectory for servo_quiet_ms,
//  (c) all arm joint speeds below still_speed.
class HaltArmTrajectory : public BT::StatefulActionNode
{
public:
  HaltArmTrajectory(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : BT::StatefulActionNode(n, c), ctx_(ctx), pause_(ctx->makeCall<Trigger>(ctx->p.servo_pause_service)),
    fjt_(ctx->actionClient<Fjt>(ctx->p.fjt_action)), move_(ctx->actionClient<MoveArm>(ctx->p.move_arm_action)),
    shear_(ctx->actionClient<Gripper>(ctx->p.blade_action)) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("confirm_timeout_ms", 1000, "ASSUMED"),
      BT::OutputPort<bool>("needs_homing", "set true: incremental encoders, every SafeStop is followed by homing")};
  }
  BT::NodeStatus onStart() override
  {
    t0_ = SteadyClock::now();
    ctx_->arm.halt();                 // no node may start a motion from now on
    setOutput("needs_homing", true);
    try {
      fjt_->async_cancel_all_goals();
      move_->async_cancel_all_goals();
      shear_->async_cancel_all_goals();   // reviewer fix 2026-12-05: SafeStop stops the shear too (open/close goals are fire-and-forget)
    } catch (const std::exception & e) {
      RCLCPP_ERROR(ctx_->node->get_logger(), "HaltArmTrajectory: cancel request failed: %s", e.what());
    }
    pause_sent_ = false;
    pause_ok_ = false;
    ctx_->emit("halt_arm_start");
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    int to_ms = 1000;
    getInput("confirm_timeout_ms", to_ms);
    // pause_servo: send when the service is up, once
    if (ctx_->p.servo_required && !pause_sent_ && pause_.serviceReady()) {
      pause_.send(std::make_shared<Trigger::Request>());
      pause_sent_ = true;
    }
    if (pause_sent_ && !pause_ok_ && pause_.done()) {
      auto r = pause_.response();
      if (r && r->success) {pause_ok_ = true; t_pause_ = SteadyClock::now();}
    }
    const bool a = noActiveGoal(ctx_->fjt_status) && noActiveGoal(ctx_->move_arm_status);
    bool b = !ctx_->p.servo_required;
    if (ctx_->p.servo_required && pause_ok_) {
      int dummy = 0;
      double age = 0.0;
      const bool seen = ctx_->servo_output_seen.get(dummy, age);
      const double since_pause = std::chrono::duration<double, std::milli>(SteadyClock::now() - t_pause_).count();
      b = since_pause >= ctx_->p.servo_quiet_ms && (!seen || age >= ctx_->p.servo_quiet_ms);
    }
    const double sp = ctx_->maxJointSpeed();
    const bool cc = sp >= 0.0 && sp < ctx_->p.still_speed;
    if (a && b && cc) {
      ctx_->emit("arm_halted");
      return BT::NodeStatus::SUCCESS;
    }
    if (std::chrono::duration<double, std::milli>(SteadyClock::now() - t0_).count() > to_ms) {
      const std::string why = std::string("arm halt not confirmed: ") + (a ? "" : "[goal still active] ") + (b ? "" : "[Servo not confirmed paused/silent] ") +
        (cc ? "" : "[joints still moving or unknown]");
      RCLCPP_ERROR(ctx_->node->get_logger(), "HaltArmTrajectory: %s", why.c_str());
      ctx_->latch.raise(why);
      pause_.forget();
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {HaltScope hs; pause_.forget();}
private:
  static bool noActiveGoal(const Cached<action_msgs::msg::GoalStatusArray> & c)
  {
    action_msgs::msg::GoalStatusArray a;
    double age = 0.0;
    if (!c.get(a, age)) {return true;}   // nothing ever published: no goal has been accepted
    for (const auto & s : a.status_list) {
      if (s.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED || s.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
        s.status == action_msgs::msg::GoalStatus::STATUS_CANCELING)
      {
        return false;
      }
    }
    return true;
  }
  CtxPtr ctx_;
  AsyncCall<Trigger> pause_;
  rclcpp_action::Client<Fjt>::SharedPtr fjt_;
  rclcpp_action::Client<MoveArm>::SharedPtr move_;
  rclcpp_action::Client<Gripper>::SharedPtr shear_;
  bool pause_sent_ = false, pause_ok_ = false;
  SteadyClock::time_point t0_, t_pause_;
};

}  // namespace

void registerArmNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx)
{
  const std::pair<const char *, Kind> kinds[] = {
    {"OrientArmToRow", Kind::OrientArmToRow}, {"MoveToLevel", Kind::MoveToLevel}, {"StepUp", Kind::StepUp}, {"StepDown", Kind::StepDown},
    {"StowArm", Kind::StowArm}, {"MoveToLookPose", Kind::MoveToLookPose}, {"MoveToBackupView", Kind::MoveToBackupView},
    {"MoveToPreCut", Kind::MoveToPreCut}, {"CartesianApproach", Kind::CartesianApproach}, {"LinearRetract", Kind::LinearRetract},
    {"RetractToSafe", Kind::RetractToSafe}, {"RecoverRetract", Kind::RecoverRetract}, {"MoveToScanView", Kind::MoveToScanView}};
  for (const auto & k : kinds) {f.registerNodeType<ArmMoveNode>(k.first, ArmMoveNode::portsFor(k.second), ctx, k.second);}
  f.registerNodeType<HaltArmTrajectory>("HaltArmTrajectory", ctx);
}

}  // namespace greenhouse_bt
