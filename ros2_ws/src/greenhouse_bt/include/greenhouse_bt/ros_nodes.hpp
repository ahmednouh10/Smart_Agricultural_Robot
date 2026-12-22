// Thin ROS client bases for BehaviorTree.CPP nodes (behaviortree_ros2 is not in Humble apt, BT_DESIGN.md 6.1).
// Rules every derived node inherits:
//  - tick thread never waits (no spin, no future.wait): it sends, then polls shared state filled by executor callbacks;
//  - onHalted() is final here: it sets the in_halt flag, only sends a cancel request (async), never starts a goal;
//  - callbacks hold shared state, so a reply after halt/destroy is harmless.
#pragma once
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "greenhouse_bt/async_call.hpp"
#include "greenhouse_bt/bt_context.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace greenhouse_bt
{

using CtxPtr = std::shared_ptr<BtContext>;

// Cancel a goal without ever throwing. rclcpp_action throws UnknownGoalHandleError when the client has already dropped the
// handle (the result arrived first); a halt/timeout must treat that as "already finished" (reviewer fix 2026-12-05, test
// Tree.UnhealthyDuringTheCutEndsInSafeStop). Any other exception is logged, never propagated into the tick/halt thread.
template<class ClientPtr, class HandlePtr>
inline void safeCancelGoal(const ClientPtr & client, const HandlePtr & handle, const rclcpp::Logger & log)
{
  if (!client || !handle) {return;}
  try {
    client->async_cancel_goal(handle);
  } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
    // goal already finished and forgotten by the client: nothing to cancel
    RCLCPP_WARN(log, "cancel skipped: goal %s is no longer known to the action client (already finished)",
      rclcpp_action::to_string(handle->get_goal_id()).c_str());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(log, "cancel of an action goal failed: %s", e.what());
  }
}

template<class A>
class RosActionNode : public BT::StatefulActionNode
{
public:
  using Goal = typename A::Goal;
  using Feedback = typename A::Feedback;
  using GoalHandle = rclcpp_action::ClientGoalHandle<A>;
  using Wrapped = typename GoalHandle::WrappedResult;

  RosActionNode(const std::string & name, const BT::NodeConfig & cfg, CtxPtr ctx, const std::string & action_name)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)), action_name_(action_name),
    client_(ctx_->template actionClient<A>(action_name)) {}

  BT::NodeStatus onStart() final
  {
    sh_ = std::make_shared<Shared>();
    t_start_ = SteadyClock::now();
    t_phase_ = t_start_;
    phase_ = Phase::Preflight;
    sent_ = false;
    return advance();
  }

  BT::NodeStatus onRunning() final {return advance();}

  void onHalted() final
  {
    HaltScope hs;
    auto sh = sh_;
    if (sh) {
      std::lock_guard<std::mutex> lk(sh->m);
      sh->halted = true;
      if (sent_.load()) {
        if (sh->have_result) {
          // finished already: nothing to cancel
        } else if (sh->handle) {
          safeCancelGoal(client_, sh->handle, ctx_->node->get_logger());
        } else {
          sh->cancel_on_accept = true;   // the goal is in flight: cancel the moment it is accepted
        }
      }
    }
    onHaltedExtra(sent_.load());
  }

protected:
  // Preparation steps before the goal is sent (ownership, pause_servo, look-pose call). RUNNING = not ready yet.
  virtual BT::NodeStatus preflight() {return BT::NodeStatus::SUCCESS;}
  virtual bool buildGoal(Goal & goal) = 0;
  virtual BT::NodeStatus mapResult(const Wrapped & w)
  {
    if (w.code == rclcpp_action::ResultCode::SUCCEEDED) {return BT::NodeStatus::SUCCESS;}
    // Phase 3 (live run p3a_try11): an aborted goal left no trace and SafeStop printed "FAULT: ." -> record it for NotifyFault
    ctx_->emit("node_failure", name() + ": action goal ended with status " + std::to_string(static_cast<int>(w.code)));
    return BT::NodeStatus::FAILURE;
  }
  virtual double goalTimeoutS() const {return 0.0;}
  // Called in onHalted (non-blocking, may run on the Timeout timer thread). Never sends a goal.
  virtual void onHaltedExtra(bool /*goal_was_sent*/) {}
  // The goal got no result in time: it was cancelled but may still run. Called before onFinished.
  virtual void onGoalTimeout() {}
  // Called on every end of the node except halt (SUCCESS or FAILURE).
  virtual void onFinished(BT::NodeStatus /*status*/) {}
  // Returns a hook run by the executor thread when the goal reaches a terminal state (result, rejection), also after a halt.
  virtual std::function<void()> terminalHook() {return nullptr;}

  BT::NodeStatus fail(const std::string & why)
  {
    RCLCPP_WARN(ctx_->node->get_logger(), "%s (%s): %s", name().c_str(), action_name_.c_str(), why.c_str());
    ctx_->emit("node_failure", name() + ": " + why);
    return finish(BT::NodeStatus::FAILURE);
  }
  BT::NodeStatus finish(BT::NodeStatus s)
  {
    onFinished(s);
    return s;
  }
  bool sent() const {return sent_.load();}

  CtxPtr ctx_;
  std::string action_name_;
  typename rclcpp_action::Client<A>::SharedPtr client_;

private:
  enum class Phase { Preflight, WaitServer, Send, Wait };
  struct Shared
  {
    std::mutex m;
    typename GoalHandle::SharedPtr handle;
    bool rejected = false;
    bool halted = false;
    bool cancel_on_accept = false;
    bool have_result = false;
    Wrapped result;
    std::function<void()> hook;
  };

  BT::NodeStatus advance()
  {
    if (phase_ == Phase::Preflight) {
      const auto s = preflight();
      if (s == BT::NodeStatus::FAILURE) {return fail("preflight failed");}
      if (s == BT::NodeStatus::RUNNING) {return BT::NodeStatus::RUNNING;}
      phase_ = Phase::WaitServer;
      t_phase_ = SteadyClock::now();
    }
    if (phase_ == Phase::WaitServer) {
      if (!client_->action_server_is_ready()) {
        const double ms = std::chrono::duration<double, std::milli>(SteadyClock::now() - t_phase_).count();
        if (ms > ctx_->p.server_wait_ms) {return fail("action server not available");}
        return BT::NodeStatus::RUNNING;
      }
      phase_ = Phase::Send;
    }
    if (phase_ == Phase::Send) {
      Goal goal;
      if (!buildGoal(goal)) {return fail("goal could not be built");}
      if (!ctx_->allowMotionSend(name())) {return fail("send refused");}
      auto sh = sh_;
      sh->hook = terminalHook();
      typename rclcpp_action::Client<A>::SendGoalOptions opt;
      auto client = client_;
      opt.goal_response_callback = [sh, client](typename GoalHandle::SharedPtr h) {
          std::function<void()> hook;
          {
            std::lock_guard<std::mutex> lk(sh->m);
            if (!h) {
              sh->rejected = true;
              hook = sh->hook;
            } else {
              sh->handle = h;
              if (sh->cancel_on_accept) {safeCancelGoal(client, h, rclcpp::get_logger("greenhouse_bt"));}
            }
          }
          if (hook) {hook();}
        };
      opt.result_callback = [sh](const Wrapped & w) {
          std::function<void()> hook;
          {
            std::lock_guard<std::mutex> lk(sh->m);
            sh->result = w;
            sh->have_result = true;
            hook = sh->hook;
          }
          if (hook) {hook();}
        };
      client_->async_send_goal(goal, opt);
      sent_ = true;
      t_phase_ = SteadyClock::now();
      phase_ = Phase::Wait;
      return BT::NodeStatus::RUNNING;
    }
    // Phase::Wait
    auto sh = sh_;
    std::lock_guard<std::mutex> lk(sh->m);
    if (sh->rejected) {return fail("goal rejected");}
    if (sh->have_result) {
      const auto s = mapResult(sh->result);
      if (s == BT::NodeStatus::RUNNING) {return s;}   // a derived node may need more ticks (e.g. Servo-stopped confirmation)
      return finish(s);
    }
    const double to = goalTimeoutS();
    if (to > 0.0 && std::chrono::duration<double>(SteadyClock::now() - t_phase_).count() > to) {
      if (sh->handle) {safeCancelGoal(client_, sh->handle, ctx_->node->get_logger());} else {sh->cancel_on_accept = true;}
      RCLCPP_WARN(ctx_->node->get_logger(), "%s: no result after %.1f s, goal cancelled", name().c_str(), to);
      ctx_->emit("node_failure", name() + ": timeout");
      onGoalTimeout();
      onFinished(BT::NodeStatus::FAILURE);
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  std::shared_ptr<Shared> sh_;
  Phase phase_ = Phase::Preflight;
  std::atomic<bool> sent_{false};
  SteadyClock::time_point t_start_, t_phase_;
};

// One service call, polled. The decision logic is in handle().
template<class Srv>
class RosServiceNode : public BT::StatefulActionNode
{
public:
  using Request = typename Srv::Request;
  using Response = typename Srv::Response;

  RosServiceNode(const std::string & name, const BT::NodeConfig & cfg, CtxPtr ctx, const std::string & service_name)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)), service_name_(service_name),
    call_(ctx_->template makeCall<Srv>(service_name)) {}

  BT::NodeStatus onStart() final
  {
    t_ = SteadyClock::now();
    sent_ = false;
    return advance();
  }
  BT::NodeStatus onRunning() final {return advance();}
  void onHalted() final
  {
    HaltScope hs;
    call_.forget();   // the answer (if any) is ignored; nothing is waited for
    onHaltedExtra();
  }

protected:
  virtual bool buildRequest(Request & req) = 0;
  // SUCCESS / FAILURE from the answer
  virtual BT::NodeStatus handle(const Response & resp) = 0;
  virtual void onHaltedExtra() {}
  // The service is missing or silent (different from a negative answer).
  virtual void onNoAnswer(const std::string & /*why*/) {}
  virtual double timeoutS() const {return ctx_->p.service_timeout_ms / 1000.0;}

  BT::NodeStatus fail(const std::string & why)
  {
    RCLCPP_WARN(ctx_->node->get_logger(), "%s (%s): %s", name().c_str(), service_name_.c_str(), why.c_str());
    ctx_->emit("node_failure", name() + ": " + why);
    return BT::NodeStatus::FAILURE;
  }

  CtxPtr ctx_;
  std::string service_name_;
  AsyncCall<Srv> call_;

private:
  BT::NodeStatus advance()
  {
    const double ms = std::chrono::duration<double, std::milli>(SteadyClock::now() - t_).count();
    if (!sent_) {
      if (!call_.serviceReady()) {
        if (ms > ctx_->p.server_wait_ms) {onNoAnswer("service not available"); return fail("service not available");}
        return BT::NodeStatus::RUNNING;
      }
      auto req = std::make_shared<Request>();
      if (!buildRequest(*req)) {return fail("request could not be built");}
      call_.send(req);
      sent_ = true;
      t_ = SteadyClock::now();
      return BT::NodeStatus::RUNNING;
    }
    if (call_.done()) {
      auto r = call_.response();
      if (!r) {return fail("empty response");}
      return handle(*r);
    }
    if (std::chrono::duration<double>(SteadyClock::now() - t_).count() > timeoutS()) {
      call_.forget();
      onNoAnswer("no answer in time");
      return fail("no answer in time");
    }
    return BT::NodeStatus::RUNNING;
  }

  bool sent_ = false;
  SteadyClock::time_point t_;
};

}  // namespace greenhouse_bt
