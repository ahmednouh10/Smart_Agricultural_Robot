// ScopedAllowOctomap (decorator): allows the two blade links to touch the OctoMap while the child (the 30 mm stroke) runs, and ALWAYS
// puts the saved original matrix back: on SUCCESS, FAILURE and halt.
// Board O1: octomap name "<octomap>", links right_blade_link + left_blade_link (parameter `octomap_links`); a diff PlanningScene
// REPLACES the whole ACM when entry_names is not empty, so the full saved matrix with a few entries changed is sent. This node is the
// single writer of the ACM.
// Halt (tick thread under a ReactiveSequence OR the Timeout timer thread): the restore is sent WITHOUT waiting and watched by the
// context (a bad or missing answer raises the fault latch). If an apply is still in flight the restore is ordered after it.
#include <mutex>

#include "behaviortree_cpp/decorator_node.h"
#include "greenhouse_bt/acm_utils.hpp"
#include "greenhouse_bt/nodes.hpp"
#include "greenhouse_bt/ros_nodes.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"

namespace greenhouse_bt
{
namespace
{
using Apply = moveit_msgs::srv::ApplyPlanningScene;
using Get = moveit_msgs::srv::GetPlanningScene;
using Acm = moveit_msgs::msg::AllowedCollisionMatrix;
using ApplyCall = AsyncCall<Apply>;

class ScopedAllowOctomap : public BT::DecoratorNode
{
public:
  ScopedAllowOctomap(const std::string & n, const BT::NodeConfig & c, CtxPtr ctx)
  : BT::DecoratorNode(n, c), ctx_(std::move(ctx)), get_(ctx_->makeCall<Get>("/get_planning_scene")),
    apply_(std::make_shared<ApplyCall>(ctx_->makeCall<Apply>("/apply_planning_scene"))) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("links", "", "';'-separated; empty = parameter octomap_links (verified by O: the two blade links)"),
      BT::InputPort<double>("timeout_s", 1.0, "time allowed for each planning-scene answer")};
  }

  BT::NodeStatus tick() override
  {
    std::lock_guard<std::mutex> lk(m_);
    setStatus(BT::NodeStatus::RUNNING);
    double to = 1.0;
    getInput("timeout_s", to);
    const auto now = SteadyClock::now();
    const double el = std::chrono::duration<double>(now - t_).count();

    if (st_ == St::Idle) {
      if (!get_.serviceReady() || !apply_->serviceReady()) {
        if (!waiting_) {waiting_ = true; t_wait_ = now;}
        if (std::chrono::duration<double>(now - t_wait_).count() > to + ctx_->p.server_wait_ms / 1000.0) {
          waiting_ = false;
          ctx_->emit("node_failure", "ScopedAllowOctomap: planning scene services not available");
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      waiting_ = false;
      auto req = std::make_shared<Get::Request>();
      req->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
      get_.send(req);
      st_ = St::Getting;
      t_ = now;
      return BT::NodeStatus::RUNNING;
    }
    if (st_ == St::Getting) {
      if (!get_.done()) {
        if (el > to) {get_.forget(); st_ = St::Idle; ctx_->emit("node_failure", "ScopedAllowOctomap: get_planning_scene timeout"); return BT::NodeStatus::FAILURE;}
        return BT::NodeStatus::RUNNING;
      }
      auto r = get_.response();
      if (!r) {st_ = St::Idle; return BT::NodeStatus::FAILURE;}
      saved_ = r->scene.allowed_collision_matrix;   // the WHOLE original matrix
      Acm modified = saved_;
      setAllowed(modified, kOctomapName, links(), true);
      auto ap = std::make_shared<Apply::Request>();
      ap->scene.is_diff = true;
      ap->scene.allowed_collision_matrix = modified;
      apply_->send(ap);
      st_ = St::Applying;
      t_ = now;
      return BT::NodeStatus::RUNNING;
    }
    if (st_ == St::Applying) {
      if (!apply_->done()) {
        if (el > to) {
          // unanswered: the diff may still arrive and be applied. Order a restore after it and give up.
          orderRestoreAfter(apply_, "ScopedAllowOctomap apply unanswered");
          st_ = St::Idle;
          ctx_->emit("node_failure", "ScopedAllowOctomap: apply_planning_scene timeout");
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      auto r = apply_->response();
      if (!r || !r->success) {st_ = St::Idle; ctx_->emit("node_failure", "ScopedAllowOctomap: apply refused"); return BT::NodeStatus::FAILURE;}
      st_ = St::Child;
      ctx_->emit("acm_relaxed");
    }
    if (st_ == St::Child) {
      const BT::NodeStatus s = child_node_->executeTick();
      if (s == BT::NodeStatus::RUNNING) {return BT::NodeStatus::RUNNING;}
      child_status_ = s;
      resetChild();
      auto ap = std::make_shared<Apply::Request>();
      ap->scene.is_diff = true;
      ap->scene.allowed_collision_matrix = saved_;
      apply_->send(ap);
      st_ = St::Restoring;
      t_ = now;
      return BT::NodeStatus::RUNNING;
    }
    // St::Restoring
    if (!apply_->done()) {
      if (el > to) {
        apply_->forget();
        st_ = St::Idle;
        ctx_->latch.raise("ScopedAllowOctomap: ACM restore not answered");
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    auto r = apply_->response();
    st_ = St::Idle;
    if (!r || !r->success) {
      ctx_->latch.raise("ScopedAllowOctomap: ACM restore refused");
      return BT::NodeStatus::FAILURE;
    }
    ctx_->emit("acm_restored");
    return child_status_;
  }

  void halt() override
  {
    HaltScope hs;
    {
      std::lock_guard<std::mutex> lk(m_);
      double to = 1.0;
      getInput("timeout_s", to);
      switch (st_) {
        case St::Idle:
          break;                                   // nothing applied (F4: a decorator can be halted while idle)
        case St::Getting:
          get_.forget();                           // nothing applied yet
          break;
        case St::Applying:
          orderRestoreAfter(apply_, "halt while the apply was in flight");
          break;
        case St::Child: {
            // the matrix is relaxed: restore now, without waiting. `resetChild` below halts the child (its onHalted only cancels).
            auto call = fresh();
            auto ap = std::make_shared<Apply::Request>();
            ap->scene.is_diff = true;
            ap->scene.allowed_collision_matrix = saved_;
            call->send(ap);
            ctx_->watchRestore(call, to, "halt while relaxed");
            break;
          }
        case St::Restoring: {
            // the restore of the normal path is already in flight: watch it, a bad answer raises the latch
            auto inflight = apply_;
            apply_ = fresh();
            ctx_->watchRestore(inflight, to, "halt during the restore");
            break;
          }
      }
      st_ = St::Idle;
      waiting_ = false;
    }
    DecoratorNode::halt();   // halts the child (if RUNNING) and resets the status
  }

private:
  enum class St { Idle, Getting, Applying, Child, Restoring };

  std::vector<std::string> links() const
  {
    std::string l;
    getInput("links", l);
    auto v = splitLinks(l);
    return v.empty() ? ctx_->p.octomap_links : v;
  }
  std::shared_ptr<ApplyCall> fresh() {return std::make_shared<ApplyCall>(ctx_->makeCall<Apply>("/apply_planning_scene"));}

  // The apply `inflight` may still be applied by move_group: send the saved matrix only after it has been answered.
  void orderRestoreAfter(std::shared_ptr<ApplyCall> inflight, const std::string & what)
  {
    double to = 1.0;
    getInput("timeout_s", to);
    auto call = fresh();
    apply_ = fresh();   // the next activation must not touch the call that is still in flight
    Acm saved = saved_;
    ctx_->watchRestore(call, to, what, inflight, [call, saved]() {
        auto ap = std::make_shared<Apply::Request>();
        ap->scene.is_diff = true;
        ap->scene.allowed_collision_matrix = saved;
        call->send(ap);
      });
  }

  CtxPtr ctx_;
  std::mutex m_;
  St st_ = St::Idle;
  AsyncCall<Get> get_;
  std::shared_ptr<ApplyCall> apply_;
  Acm saved_;
  BT::NodeStatus child_status_ = BT::NodeStatus::FAILURE;
  SteadyClock::time_point t_, t_wait_;
  bool waiting_ = false;
};

}  // namespace

void registerScopedAllowOctomap(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx)
{
  f.registerNodeType<ScopedAllowOctomap>("ScopedAllowOctomap", ctx);
}

void registerAllNodes(BT::BehaviorTreeFactory & f, const std::shared_ptr<BtContext> & ctx)
{
  registerBasicNodes(f, ctx);
  registerPerceptionNodes(f, ctx);
  registerArmNodes(f, ctx);
  registerScopedAllowOctomap(f, ctx);
}

}  // namespace greenhouse_bt
