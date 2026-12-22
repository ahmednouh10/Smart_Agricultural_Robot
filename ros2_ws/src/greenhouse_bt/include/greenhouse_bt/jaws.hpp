// The shear and the plant. After a close command the jaws may hold a stalk until the shear has reported "closed" (cut through) or "open".
// Until then the arm must not move: it would pull on the plant. JawOpener is the check every arm motion (and the homing sweep) runs first.
// LIMIT: "open" and "closed" come from the reported blade angle. The real shear servo has no encoder (hw_config.hpp), so there the angle is the
// commanded one and a jam cannot be seen; opening first is still right.
#pragma once
#include <atomic>
#include <chrono>
#include <memory>
#include <string>

#include "control_msgs/action/gripper_command.hpp"
#include "greenhouse_bt/bt_context.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace greenhouse_bt
{

// Sends the open command; `failed` turns true when it was refused or ended without "open". False: not sent (no server, or inside a halt).
inline bool openShear(const std::shared_ptr<BtContext> & ctx, std::shared_ptr<std::atomic<bool>> failed = nullptr)
{
  using Gripper = control_msgs::action::GripperCommand;
  if (!ctx->allowMotionSend("shear")) {return false;}
  auto c = ctx->actionClient<Gripper>(ctx->p.blade_action);
  if (!c->action_server_is_ready()) {return false;}
  Gripper::Goal g;
  g.command.position = ctx->p.shear_open_rad;
  g.command.max_effort = ctx->p.shear_effort;
  auto jaws = ctx->jaws;
  const auto seq = jaws->commanded(false);
  rclcpp_action::Client<Gripper>::SendGoalOptions opt;
  opt.goal_response_callback = [failed](rclcpp_action::ClientGoalHandle<Gripper>::SharedPtr h) {if (!h && failed) {*failed = true;}};
  opt.result_callback = [failed, jaws, seq](const rclcpp_action::ClientGoalHandle<Gripper>::WrappedResult & r) {
      if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result->reached_goal) {jaws->confirmed(seq, Jaws::Open);} else if (failed) {*failed = true;}
    };
  c->async_send_goal(g, opt);
  return true;
}

class JawOpener
{
public:
  // SUCCESS: the arm may move. RUNNING: opening. FAILURE: the jaws did not open; with a plant in them that is a fault (SafeStop).
  // need_open: the coming motion needs open jaws even if nothing is held (the approach to the stalk).
  BT::NodeStatus step(const std::shared_ptr<BtContext> & ctx, bool need_open, const std::string & who)
  {
    const Jaws j = ctx->jaws->get();
    if (j == Jaws::Open || (!need_open && j != Jaws::MayHold)) {reset(); return BT::NodeStatus::SUCCESS;}
    const auto now = SteadyClock::now();
    if (!started_) {started_ = true; t0_ = now; failed_ = std::make_shared<std::atomic<bool>>(false);}
    if (!sent_) {sent_ = openShear(ctx, failed_);}
    if (!failed_->load() && std::chrono::duration<double>(now - t0_).count() < kTimeoutS) {return BT::NodeStatus::RUNNING;}
    ctx->emit("node_failure", who + ": the shear did not open");
    if (j == Jaws::MayHold) {ctx->latch.raise("the shear did not open: the jaws may still hold the plant, the arm must not move");}
    reset();
    return BT::NodeStatus::FAILURE;
  }
  void reset() {started_ = sent_ = false;}
private:
  static constexpr double kTimeoutS = 3.0;   // ASSUMED; opening takes about 0.1 s in simulation
  bool started_ = false, sent_ = false;
  std::shared_ptr<std::atomic<bool>> failed_;
  SteadyClock::time_point t0_;
};

}  // namespace greenhouse_bt
