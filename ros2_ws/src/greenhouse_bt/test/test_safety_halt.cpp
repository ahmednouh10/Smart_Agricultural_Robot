// PHASE2_TESTS_B.md S1..S5: SafeStop -> HaltArmTrajectory and the reaction time (mocked servers).
#include <gtest/gtest.h>

#include <algorithm>

#include "greenhouse_bt/executor_setup.hpp"
#include "mock_world.hpp"

using namespace gbt_test;
using greenhouse_bt::ArmState;
using MoveArm = greenhouse_interfaces::action::MoveArm;
using Fjt = control_msgs::action::FollowJointTrajectory;

namespace
{
// a client in ANOTHER node, like a MoveIt executor or RViz sending a goal behind the BT's back
class OtherClient
{
public:
  OtherClient()
  {
    node = std::make_shared<rclcpp::Node>("other_client_" + std::to_string(counter++));
    fjt = rclcpp_action::create_client<Fjt>(node, "/arm_controller/follow_joint_trajectory");
    move = rclcpp_action::create_client<MoveArm>(node, "/arm_commander/move_arm");
    exec.add_node(node);
    th = std::thread([this]() {exec.spin();});
  }
  ~OtherClient() {exec.cancel(); th.join();}
  bool ready() {return fjt->wait_for_action_server(std::chrono::seconds(5)) && move->wait_for_action_server(std::chrono::seconds(5));}
  rclcpp::Node::SharedPtr node;
  rclcpp_action::Client<Fjt>::SharedPtr fjt;
  rclcpp_action::Client<MoveArm>::SharedPtr move;
  rclcpp::executors::SingleThreadedExecutor exec;
  std::thread th;
  static inline std::atomic<int> counter{0};
};

greenhouse_bt::ExecutorParams execParams()
{
  greenhouse_bt::ExecutorParams p;
  p.n_stations = 1;
  return p;
}
}  // namespace

// ----------------------------------------------------------------------------------------------------------------------- S1
// Phase 3 fix (live run p3a_try5: the first tick found "no /safety/status received" and ran SafeStop at start):
// the executor waits until firstInputsReady() before its first tick.
TEST(Startup, FirstInputsReadyNeedsSafetyStatusAndJointStates)
{
  auto node = std::make_shared<rclcpp::Node>("startup_inputs_test");
  greenhouse_bt::BtParams bp;
  greenhouse_bt::BtContext ctx(node, bp);
  std::string missing;
  EXPECT_FALSE(greenhouse_bt::firstInputsReady(ctx, missing));
  EXPECT_NE(missing.find("/safety/status"), std::string::npos);
  EXPECT_NE(missing.find("/joint_states"), std::string::npos);
  ctx.safety.set(greenhouse_interfaces::msg::SafetyStatus());
  EXPECT_FALSE(greenhouse_bt::firstInputsReady(ctx, missing));
  EXPECT_EQ(missing.find("/safety/status"), std::string::npos);
  ctx.joints.set(sensor_msgs::msg::JointState());
  EXPECT_TRUE(greenhouse_bt::firstInputsReady(ctx, missing));
  EXPECT_TRUE(missing.empty());
}

// DIAGNOSTIC sim_safety_bypass (student request 2026-12-06): with it an E-stop / a raised fault only logs; WITHOUT it (default, positive
// control) the same inputs still stop the mission.
TEST(Startup, SimSafetyBypassOnlyLogsAndDefaultStillStops)
{
  greenhouse_interfaces::msg::SafetyStatus bad;
  bad.estop = true;
  for (const bool bypass : {false, true}) {
    auto node = std::make_shared<rclcpp::Node>(std::string("bypass_test_") + (bypass ? "on" : "off"));
    greenhouse_bt::BtParams bp;
    bp.sim_safety_bypass = bypass;
    greenhouse_bt::BtContext ctx(node, bp);
    ctx.safety.set(bad);
    std::string why;
    EXPECT_EQ(ctx.systemHealthy(1e9, why), bypass) << why;
    EXPECT_FALSE(ctx.systemHealthyRaw(1e9, why));                 // the guard itself still sees the E-stop
    EXPECT_NE(why.find("E-stop"), std::string::npos);
    ctx.latch.raise("RecoverRetract failed: the arm could not be retracted");
    EXPECT_EQ(ctx.latch.isSet(), !bypass);
    if (bypass) {EXPECT_NE(ctx.latch.lastBypassed().find("RecoverRetract"), std::string::npos);}
  }
  EXPECT_FALSE(greenhouse_bt::BtParams().sim_safety_bypass);    // default OFF
}

TEST(SafeStop, HaltArmCancelsAllGoalsOfAllClientsAndPausesServo)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->fjt->mode = Mode::HOLD;
  fx.world->move_arm->mode = Mode::HOLD;
  OtherClient oc;
  ASSERT_TRUE(oc.ready());
  Fjt::Goal fg;
  fg.trajectory.joint_names = {"lift_joint"};
  oc.fjt->async_send_goal(fg);
  MoveArm::Goal mg;
  mg.mode = MoveArm::Goal::NAMED;
  mg.named_target = "stow";
  oc.move->async_send_goal(mg);
  ASSERT_TRUE(waitFor([&]() {return fx.world->fjt->n_goals.load() == 1 && fx.world->move_arm->n_goals.load() == 1;}, 3.0));

  auto t = fx.make("<HaltArmTrajectory needs_homing=\"{needs_homing}\"/>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_GE(fx.world->fjt->n_cancels.load(), 1);
  EXPECT_GE(fx.world->move_arm->n_cancels.load(), 1);
  EXPECT_TRUE(waitFor([&]() {return fx.world->fjt->n_done.load() == 1 && fx.world->move_arm->n_done.load() == 1;}, 2.0));
  EXPECT_GE(fx.world->count("/servo_node/pause_servo:call"), 1);
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Halted);
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing"));
  EXPECT_EQ(fx.world->fjt->n_goals.load(), 1);          // the node sent no goal
  EXPECT_EQ(fx.world->move_arm->n_goals.load(), 1);
  EXPECT_FALSE(fx.ctx->latch.isSet());
}

// Reviewer addition 2026-12-05 (S1 extension): a shear open/close goal is fire-and-forget, so SafeStop must cancel it too.
TEST(SafeStop, HaltArmAlsoCancelsShearGoals)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->gripper->mode = Mode::HOLD;
  auto c = fx.ctx->actionClient<control_msgs::action::GripperCommand>(fx.ctx->p.blade_action);
  ASSERT_TRUE(c->wait_for_action_server(std::chrono::seconds(3)));
  control_msgs::action::GripperCommand::Goal g;
  g.command.position = 0.0;
  c->async_send_goal(g);
  ASSERT_TRUE(waitFor([&]() {return fx.world->gripper->n_goals.load() == 1;}, 3.0));
  auto t = fx.make("<HaltArmTrajectory needs_homing=\"{needs_homing}\"/>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(waitFor([&]() {return fx.world->gripper->n_cancels.load() >= 1;}, 2.0));
  EXPECT_TRUE(waitFor([&]() {return fx.world->gripper->n_done.load() == 1;}, 2.0));   // the held goal ended (canceled)
  EXPECT_EQ(fx.world->gripper->n_goals.load(), 1);                                    // the halt sent no new shear goal
}

// ----------------------------------------------------------------------------------------------------------------------- S2 (+PC3)
TEST(SafeStop, ConfirmationIsByStateNotByTheCallReturning)
{
  struct Case {const char * name; std::function<void(MockWorld &)> setup; const char * expect;};
  const Case cases[] = {
    {"goal ignores the cancel (PC3)", [](MockWorld & w) {w.fjt->mode = Mode::IGNORE_CANCEL;}, "goal still active"},
    {"Servo output keeps arriving", [](MockWorld & w) {w.servo_noise = true;}, "Servo"},
    {"pause_servo refused", [](MockWorld & w) {w.pause_ok = false;}, "Servo"},
    {"joints still moving", [](MockWorld & w) {w.joint_speed = 0.5;}, "joints"},
  };
  for (const auto & c : cases) {
    Fixture fx;
    ASSERT_TRUE(fx.ready) << c.name;
    fx.world->fjt->mode = Mode::HOLD;
    if (std::string(c.name).find("PC3") != std::string::npos) {fx.world->fjt->mode = Mode::IGNORE_CANCEL;}
    OtherClient oc;
    ASSERT_TRUE(oc.ready());
    Fjt::Goal fg;
    oc.fjt->async_send_goal(fg);
    ASSERT_TRUE(waitFor([&]() {return fx.world->fjt->n_goals.load() == 1;}, 3.0)) << c.name;
    c.setup(*fx.world);
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    auto t = fx.make("<HaltArmTrajectory confirm_timeout_ms=\"600\" needs_homing=\"{needs_homing}\"/>");
    const auto t0 = Clock::now();
    EXPECT_EQ(fx.run(t, 3.0), BT::NodeStatus::FAILURE) << c.name;
    EXPECT_LT(msSince(t0), 1300.0) << c.name;
    EXPECT_TRUE(fx.ctx->latch.isSet()) << c.name;
    EXPECT_NE(fx.ctx->latch.reason().find(c.expect), std::string::npos) << c.name << ": " << fx.ctx->latch.reason();
    EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing")) << c.name;
    EXPECT_EQ(fx.ctx->arm.state(), ArmState::Halted) << c.name;
  }
}

// ----------------------------------------------------------------------------------------------------------------------- S3
TEST(SafeStop, SafeStopSubtreeEndsWaitingForTheOperatorAndResetClearsIt)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.factory.registerBehaviorTreeFromFile(std::string(TREE_DIR) + "/main_tree.xml");
  auto t = fx.factory.createTree("SafeStop");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams());
  fx.ctx->latch.raise("test fault");
  EXPECT_EQ(fx.run(t, 2.5), BT::NodeStatus::RUNNING);    // parked in WaitForOperatorReset
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing"));
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Halted);
  bool halted = false, notified = false;
  for (const auto & e : fx.ctx->events()) {if (e.name == "arm_halted") {halted = true;} if (e.name == "fault_notified") {notified = true;}}
  EXPECT_TRUE(halted);
  EXPECT_TRUE(notified);
  bool text = false;
  for (const auto & s : fx.world->statusTexts()) {if (s.find("FAULT") != std::string::npos) {text = true;}}
  EXPECT_TRUE(text);
  EXPECT_EQ(fx.world->count("/get_planning_scene:call"), 1);   // VerifyAcmClosed ran in SafeStop
  // the operator resets: hardware healthy -> SUCCESS, latch cleared, arm Idle again
  fx.world->say("reset");
  EXPECT_EQ(fx.run(t, 3.0), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(fx.ctx->latch.isSet());
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing"));   // homing still pending
}

TEST(SafeStop, FailingHaltStillRunsTheRestOfSafeStop)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->fjt->mode = Mode::IGNORE_CANCEL;
  OtherClient oc;
  ASSERT_TRUE(oc.ready());
  oc.fjt->async_send_goal(Fjt::Goal());
  ASSERT_TRUE(waitFor([&]() {return fx.world->fjt->n_goals.load() == 1;}, 3.0));
  fx.factory.registerBehaviorTreeFromFile(std::string(TREE_DIR) + "/main_tree.xml");
  auto t = fx.factory.createTree("SafeStop");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams());
  EXPECT_EQ(fx.run(t, 3.5), BT::NodeStatus::RUNNING);    // ForceSuccess: the later steps still ran
  bool notified = false;
  for (const auto & e : fx.ctx->events()) {if (e.name == "fault_notified") {notified = true;}}
  EXPECT_TRUE(notified);
  EXPECT_TRUE(fx.ctx->latch.isSet());                    // the failed confirmation raised the latch
  EXPECT_TRUE(fx.ctx->lockValue());                      // HoldChassis(wait_settled=false) engaged the lock
}

// ----------------------------------------------------------------------------------------------------------------------- S4
TEST(SafeStop, HaltReactionTimeUnder100ms)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->mode = Mode::HOLD;
  const std::string xml =
    "<Fallback><ReactiveSequence><SystemHealthy/><MoveToLookPose leaf=\"leaf0\"/></ReactiveSequence>"
    "<HaltArmTrajectory needs_homing=\"{needs_homing}\"/></Fallback>";
  std::vector<double> lat;
  const int N = 30;
  for (int i = 0; i < N; ++i) {
    fx.world->setSafety(fx.world->safetyOk());
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    fx.ctx->latch.clear();
    fx.ctx->arm.resetFromHalted();
    auto t = fx.make(xml);
    const int g0 = fx.world->move_arm->n_goals.load();
    const int c0 = fx.world->move_arm->n_cancels.load();
    ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.world->move_arm->n_goals.load() > g0;}, 3.0, 20)) << i;
    std::atomic<bool> seen{false};
    Clock::time_point t_cancel;
    std::thread watcher([&]() {
        while (!seen) {
          if (fx.world->move_arm->n_cancels.load() > c0) {t_cancel = Clock::now(); seen = true; return;}
          std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
      });
    std::thread ticker([&]() {
        const auto t1 = Clock::now();
        while (!seen && msSince(t1) < 1500) {t.tickOnce(); std::this_thread::sleep_for(std::chrono::milliseconds(20));}   // 50 Hz tick
      });
    std::this_thread::sleep_for(std::chrono::milliseconds(37 + (i % 5) * 4));   // vary the phase against the 20 ms periods
    auto s = fx.world->safetyOk();
    s.estop = true; s.healthy = false;
    const auto t_inj = Clock::now();
    fx.world->setSafety(s);
    ticker.join();
    watcher.join();
    ASSERT_TRUE(seen) << "no cancel in injection " << i;
    lat.push_back(std::chrono::duration<double, std::milli>(t_cancel - t_inj).count());
    // let HaltArm finish, then clean up
    fx.tickUntil(t, [&]() {return fx.ctx->arm.state() == ArmState::Halted;}, 1.0, 20);
    t.haltTree();
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
  }
  const double mx = *std::max_element(lat.begin(), lat.end());
  double sum = 0;
  for (double l : lat) {sum += l;}
  std::cout << "[ INFO ] halt reaction (setSafety -> cancel seen by the mock): n=" << lat.size() << " mean=" << sum / lat.size() << " ms max=" << mx << " ms\n";
  EXPECT_LE(mx, 100.0);
}

// ----------------------------------------------------------------------------------------------------------------------- S5
TEST(SafeStop, NoArmGoalAfterSafeStopUntilHomed)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<Sequence><HaltArmTrajectory needs_homing=\"{needs_homing}\"/><StowArm/></Sequence>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->move_arm->n_goals.load(), 0);
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
