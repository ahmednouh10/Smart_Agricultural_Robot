// PHASE2_TESTS_B.md A1..A12: arm motion nodes against mocked servers (in-process rclcpp).
#include <gtest/gtest.h>

#include "behaviortree_cpp/action_node.h"
#include "mock_world.hpp"

using namespace gbt_test;
using greenhouse_bt::ArmState;
using greenhouse_bt::CutPlan;
using MoveArm = greenhouse_interfaces::action::MoveArm;

namespace
{
const char * PAUSE = "/servo_node/pause_servo:call";
const char * GOAL = "/arm_commander/move_arm:goal";

CutPlan plan()
{
  CutPlan p;
  p.leaf_id = "leaf0";
  p.cut_point.header.frame_id = "base_footprint";
  p.cut_point.pose.position.x = 0.5;
  p.cut_point.pose.position.y = 0.3;
  p.cut_point.pose.position.z = 0.4;
  p.cut_point.pose.orientation.w = 1.0;
  p.pitch = -1.0471976;
  p.valid = true;
  return p;
}

BT::Tree mk(Fixture & fx, const std::string & body)
{
  auto t = fx.make(body);
  t.rootBlackboard()->set("cut_plan", plan());
  t.rootBlackboard()->set<int>("zl", 0);
  return t;
}

// what the node reported: shown when a test fails
std::string told(Fixture & fx) {std::string t = "events:"; for (const auto & e : fx.ctx->events()) {t += " [" + e.name + " " + e.detail + "]";} return t;}

// positive control PC1: a node that (wrongly) sends a goal while halted
class BadHaltNode : public BT::StatefulActionNode
{
public:
  BadHaltNode(const std::string & n, const BT::NodeConfig & c, std::shared_ptr<greenhouse_bt::BtContext> ctx) : BT::StatefulActionNode(n, c), ctx_(ctx) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override {return BT::NodeStatus::RUNNING;}
  void onHalted() override {greenhouse_bt::HaltScope hs; ctx_->allowMotionSend("BadHaltNode");}
private:
  std::shared_ptr<greenhouse_bt::BtContext> ctx_;
};
}  // namespace

// ----------------------------------------------------------------------------------------------------------------------- A1
TEST(ArmNodes, PauseServoBeforeEveryMoveArmGoal)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  const std::vector<std::string> nodes = {
    "<OrientArmToRow side=\"LEFT\"/>", "<MoveToLevel side=\"LEFT\" z_level=\"1\"/>", "<StepUp side=\"LEFT\" z_level=\"{zl}\"/>",
    "<StowArm/>", "<MoveToLookPose leaf=\"leaf0\"/>", "<MoveToBackupView leaf=\"leaf0\"/>", "<MoveToPreCut cut_plan=\"{cut_plan}\"/>",
    "<CartesianApproach cut_plan=\"{cut_plan}\"/>", "<LinearRetract/>", "<RetractToSafe side=\"LEFT\"/>", "<RecoverRetract side=\"LEFT\"/>"};
  for (const auto & n : nodes) {
    fx.world->clearEvents();
    auto t = mk(fx, n);
    EXPECT_EQ(fx.run(t, 6.0), BT::NodeStatus::SUCCESS) << n << " " << told(fx);
    EXPECT_EQ(fx.world->count(PAUSE), 1) << n;
    EXPECT_EQ(fx.world->count(GOAL), 1) << n;
    EXPECT_LT(fx.world->firstSeq(PAUSE), fx.world->firstSeq(GOAL)) << n;
    ASSERT_TRUE(waitFor([&]() {return fx.ctx->arm.state() == ArmState::Idle;}, 1.0)) << n;
  }
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

// ----------------------------------------------------------------------------------------------------------------------- A2
TEST(ArmNodes, PauseRefusedOrMissingMeansNoGoal)
{
  greenhouse_bt::BtParams p;
  p.server_wait_ms = 700;
  Fixture fx(p);
  ASSERT_TRUE(fx.ready);
  fx.world->pause_ok = false;
  auto t = mk(fx, "<StowArm/>");
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->count(GOAL), 0);
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);

  fx.world->pause_ok = true;
  fx.world->pause->disable();
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  auto t2 = mk(fx, "<StowArm/>");
  EXPECT_EQ(fx.run(t2, 5.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->count(GOAL), 0);
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

// ----------------------------------------------------------------------------------------------------------------------- A3
TEST(ArmNodes, HaltWhileWaitingForPauseSendsNothing)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->pause->delay_ms = 500;
  auto t = mk(fx, "<MoveToLookPose leaf=\"leaf0\"/>");
  for (int i = 0; i < 6; ++i) {t.tickOnce(); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  const auto t0 = Clock::now();
  t.haltTree();
  EXPECT_LT(msSince(t0), 50.0);
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);       // nothing was sent: ownership released at once
  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  EXPECT_EQ(fx.world->count(GOAL), 0);
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

TEST(ArmNodes, HaltWhileGoalInFlightCancelsOnAcceptance)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->accept_delay_ms = 400;
  fx.world->move_arm->mode = Mode::HOLD;
  auto t = mk(fx, "<StowArm/>");
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.world->count(PAUSE) == 1;}, 3.0));
  for (int i = 0; i < 5; ++i) {t.tickOnce(); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  const auto t0 = Clock::now();
  t.haltTree();
  EXPECT_LT(msSince(t0), 50.0);
  ASSERT_TRUE(waitFor([&]() {return fx.world->move_arm->n_cancels.load() == 1;}, 2.0));
  ASSERT_TRUE(waitFor([&]() {return fx.ctx->arm.state() == ArmState::Idle;}, 2.0));   // cancelled result releases the token
  EXPECT_EQ(fx.world->move_arm->n_goals.load(), 1);
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

TEST(ArmNodes, HaltWhileRunningCancelsOnceAndIsNonBlocking)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->mode = Mode::IGNORE_CANCEL;       // a server that never reacts: halt must still return at once
  auto t = mk(fx, "<StowArm/>");
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.world->count(GOAL) == 1;}, 3.0));
  for (int i = 0; i < 5; ++i) {t.tickOnce(); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  const auto t0 = Clock::now();
  t.haltTree();
  EXPECT_LT(msSince(t0), 50.0);
  ASSERT_TRUE(waitFor([&]() {return fx.world->move_arm->n_cancels.load() >= 1;}, 2.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_EQ(fx.world->move_arm->n_cancels.load(), 1);
  EXPECT_EQ(fx.world->move_arm->n_goals.load(), 1);    // no new goal
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Cancelling);
  fx.world->move_arm->release = true;                  // the cancelled goal finishes: ownership returns to Idle
  EXPECT_TRUE(waitFor([&]() {return fx.ctx->arm.state() == ArmState::Idle;}, 2.0));
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

// ------------------------------------------------------------------------- scan views: a failed motion skips the view, "no more views" ends the scan
TEST(ArmNodes, FailedScanMotionSkipsOnlyThatView)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->mode = Mode::ABORT;
  auto t = mk(fx, "<MoveToScanView side=\"LEFT\" z_level=\"3\" index=\"0\"/>");
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::SUCCESS);
  auto look = mk(fx, "<MoveToLookPose leaf=\"leaf0\"/>");                        // every other arm motion still fails
  EXPECT_EQ(fx.run(look, 5.0), BT::NodeStatus::FAILURE);
  fx.world->move_arm->mode = Mode::SUCCEED;
  fx.world->look_pose->handler = [](const gi::srv::GetLookPose::Request &, gi::srv::GetLookPose::Response & r) {r.success = false;};
  auto end = mk(fx, "<MoveToScanView side=\"LEFT\" z_level=\"3\" index=\"9\"/>");
  EXPECT_EQ(fx.run(end, 5.0), BT::NodeStatus::FAILURE);                          // no more views
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

// mission real_c10: planning a close-up angle took 3 s, the tree gave up after 2 s and 24 of 30 angles were lost without a picture
TEST(ArmNodes, SlowLookPoseAnswerIsAwaitedWhenTheLimitAllowsIt)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  const auto quick = fx.world->look_pose->handler;
  fx.world->look_pose->handler = [quick](const gi::srv::GetLookPose::Request & q, gi::srv::GetLookPose::Response & r) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2600));
      quick(q, r);
    };
  fx.ctx->p.look_timeout_ms = 30000;
  auto t = mk(fx, "<MoveToLookPose leaf=\"leaf0\"/>");
  EXPECT_EQ(fx.run(t, 8.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

// ----------------------------------------------------------------------------------------------------------------------- A4
TEST(ArmNodes, HaltFromTimeoutTimerThread)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->mode = Mode::HOLD;
  auto t = mk(fx, "<Timeout msec=\"300\"><MoveToLookPose leaf=\"leaf0\"/></Timeout>");
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::FAILURE);
  ASSERT_TRUE(waitFor([&]() {return fx.world->move_arm->n_cancels.load() == 1;}, 2.0));
  ASSERT_TRUE(waitFor([&]() {return fx.ctx->arm.state() == ArmState::Idle;}, 2.0));
  EXPECT_EQ(fx.world->move_arm->n_goals.load(), 1);
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

// ----------------------------------------------------------------------------------------------------------------------- A5 (PC1)
TEST(ArmNodes, PositiveControlDetectsGoalFromOnHalted)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.factory.registerNodeType<BadHaltNode>("BadHalt", fx.ctx);
  auto t = fx.make("<BadHalt/>");
  t.tickOnce();
  t.haltTree();
  EXPECT_EQ(fx.ctx->halt_violations.load(), 1);
}

// ----------------------------------------------------------------------------------------------------------------------- A6
TEST(ArmNodes, OnlyOneCommanderAtATime)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->mode = Mode::HOLD;
  auto t = mk(fx, "<Parallel success_count=\"2\" failure_count=\"1\"><MoveToLookPose leaf=\"leaf0\"/><MoveToBackupView leaf=\"leaf0\"/></Parallel>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(fx.ctx->latch.isSet());
  EXPECT_NE(fx.ctx->latch.reason().find("not idle"), std::string::npos) << fx.ctx->latch.reason();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_LE(fx.world->move_arm->n_goals.load(), 1);
}

TEST(ArmNodes, ServoOnlyAfterPreCutAndExcludesPlannedMotion)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  // 1. Refine without MoveToPreCut: refused, latch raised, no aligner goal
  auto t0 = mk(fx, "<RefineTargetAtStandoff cut_plan=\"{cut_plan}\"/>");
  EXPECT_EQ(fx.run(t0, 3.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(fx.ctx->latch.isSet());
  EXPECT_EQ(fx.world->align->n_goals.load(), 0);
  fx.ctx->latch.clear();
  // 2. MoveToPreCut sets at_precut; Refine takes the Servo token and holds it
  auto t1 = mk(fx, "<MoveToPreCut cut_plan=\"{cut_plan}\"/>");
  EXPECT_EQ(fx.run(t1, 4.0), BT::NodeStatus::SUCCESS);
  ASSERT_TRUE(waitFor([&]() {return fx.ctx->arm.atPreCut();}, 1.0));
  fx.world->align->mode = Mode::HOLD;
  auto t2 = mk(fx, "<RefineTargetAtStandoff cut_plan=\"{cut_plan}\"/>");
  ASSERT_TRUE(fx.tickUntil(t2, [&]() {return fx.world->align->n_goals.load() == 1;}, 3.0));
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::ServoActive);
  // 3. a planned motion while Servo is active is refused
  const int goals_before = fx.world->move_arm->n_goals.load();
  auto t3 = mk(fx, "<StowArm/>");
  EXPECT_EQ(fx.run(t3, 2.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(fx.ctx->latch.isSet());
  EXPECT_EQ(fx.world->move_arm->n_goals.load(), goals_before);
  fx.ctx->latch.clear();
  // 4. aligner finishes: back to Idle; any other motion clears at_precut
  fx.world->align->release = true;
  EXPECT_TRUE(fx.tickUntil(t2, [&]() {return fx.ctx->arm.state() == ArmState::Idle;}, 3.0));
  auto t4 = mk(fx, "<StowArm/>");
  EXPECT_EQ(fx.run(t4, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(fx.ctx->arm.atPreCut());
}

// ----------------------------------------------------------------------------------------------------------------------- A7
TEST(Homing, HomeArmIfNeededRespectsNeedsHoming)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  // (i) not needed and position valid: SUCCESS at once, nothing sent
  auto t = mk(fx, "<HomeArmIfNeeded needs_homing=\"{needs_homing}\"/>");
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(fx.world->nModes(), 0);
  // (ii) needed: HOME_ARM once, wait for homing true then false and position valid
  auto t2 = mk(fx, "<HomeArmIfNeeded needs_homing=\"{needs_homing}\"/>");
  t2.rootBlackboard()->set<bool>("needs_homing", true);
  auto s = fx.world->getSafety();
  s.position_valid_arm = false;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  for (int i = 0; i < 10; ++i) {EXPECT_EQ(t2.tickOnce(), BT::NodeStatus::RUNNING); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  EXPECT_EQ(fx.world->modesCopy(), std::vector<int>({3}));
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Homing);
  s.homing = true;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  EXPECT_EQ(t2.tickOnce(), BT::NodeStatus::RUNNING);
  s.homing = false; s.position_valid_arm = true;
  fx.world->setSafety(s);
  EXPECT_TRUE(fx.tickUntil(t2, [&]() {return !t2.rootBlackboard()->get<bool>("needs_homing");}, 2.0));
  EXPECT_EQ(fx.world->modesCopy(), std::vector<int>({3}));
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

TEST(Homing, EstopDuringHomingHoldsAndFails)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<HomeArmIfNeeded needs_homing=\"{needs_homing}\"/>");
  t.rootBlackboard()->set<bool>("needs_homing", true);
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  auto s = fx.world->getSafety();
  s.estop = true;
  fx.world->setSafety(s);
  EXPECT_TRUE(fx.tickUntil(t, [&]() {return t.rootNode()->status() == BT::NodeStatus::FAILURE || t.rootNode()->status() == BT::NodeStatus::IDLE;}, 2.0));
  ASSERT_TRUE(waitFor([&]() {return fx.world->nModes() >= 2;}, 1.0));
  EXPECT_EQ(fx.world->modesCopy().back(), 2);           // HOLD
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

TEST(Homing, InvalidPositionForcesHomingEvenWithoutFlag)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto s = fx.world->getSafety();
  s.position_valid_arm = false;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto t = mk(fx, "<HomeArmIfNeeded needs_homing=\"{needs_homing}\"/>");
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  // the mode command travels over a topic to the mock: wait for delivery (reviewer fix 2026-12-05: the check raced the
  // subscription), then make sure it was sent exactly once (criterion A7 unchanged)
  ASSERT_TRUE(waitFor([&]() {return fx.world->nModes() >= 1;}, 1.0));
  for (int i = 0; i < 10; ++i) {EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  EXPECT_EQ(fx.world->modesCopy(), std::vector<int>({3}));
}

// Review bug 5 (2026-12-22): the encoders keep position_valid_arm true, so a HOME_ARM that was lost or refused looked like a finished homing.
TEST(Homing, IgnoredHomingRequestFails)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<HomeArmIfNeeded needs_homing=\"{needs_homing}\"/>");
  t.rootBlackboard()->set<bool>("needs_homing", true);   // position_valid_arm stays true, homing never becomes true
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing")) << "still not homed";
  ASSERT_TRUE(waitFor([&]() {return fx.world->nModes() >= 2;}, 1.0));
  EXPECT_EQ(fx.world->modesCopy(), std::vector<int>({3, 2}));
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

// A homing shorter than the time between two ticks still counts: it is noted when the status message arrives, not when the tree ticks.
TEST(Homing, ShortHomingBetweenTwoTicksIsSeen)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<HomeArmIfNeeded needs_homing=\"{needs_homing}\"/>");
  t.rootBlackboard()->set<bool>("needs_homing", true);
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  auto s = fx.world->getSafety();
  s.homing = true; fx.world->setSafety(s); std::this_thread::sleep_for(std::chrono::milliseconds(100));
  s.homing = false; fx.world->setSafety(s); std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(fx.run(t, 1.0), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(t.rootBlackboard()->get<bool>("needs_homing"));
}

// ----------------------------------------------------------------------------------------------------------------------- A8
TEST(Homing, ArmGoalsAreRefusedBeforeHoming)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<StowArm/>");
  t.rootBlackboard()->set<bool>("needs_homing", true);
  EXPECT_EQ(fx.run(t, 3.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->count(GOAL), 0);
  EXPECT_TRUE(fx.ctx->latch.isSet());
  fx.ctx->latch.clear();
  auto s = fx.world->getSafety();
  s.position_valid_arm = false;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto t2 = mk(fx, "<StowArm/>");
  EXPECT_EQ(fx.run(t2, 3.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->count(GOAL), 0);
  EXPECT_TRUE(fx.ctx->latch.isSet());
}

// ----------------------------------------------------------------------------------------------------------------------- A9
TEST(ArmGeometry, SafePoseLevelsAndLines)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto goalN = [&](int i) {std::lock_guard<std::mutex> lk(fx.world->move_arm->m); return fx.world->move_arm->goals.at(i);};
  auto t = mk(fx, "<Sequence><MoveToLevel side=\"LEFT\" z_level=\"2\"/><RetractToSafe side=\"RIGHT\"/>"
    "<StepUp side=\"LEFT\" z_level=\"{zl}\"/><LinearRetract/><CartesianApproach cut_plan=\"{cut_plan}\"/><MoveToPreCut cut_plan=\"{cut_plan}\"/></Sequence>");
  EXPECT_EQ(fx.run(t, 12.0), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(fx.world->move_arm->n_goals.load(), 6);
  auto g0 = goalN(0);
  EXPECT_EQ(g0.mode, MoveArm::Goal::POSE);
  EXPECT_EQ(g0.tcp_position.header.frame_id, "base_link");
  EXPECT_NEAR(g0.tcp_position.point.x, 0.30, 1e-9);
  EXPECT_NEAR(g0.tcp_position.point.y, 0.26, 1e-9);
  EXPECT_NEAR(g0.tcp_position.point.z, 0.2151 + 0.20 + 2 * 0.05, 1e-9);   // band 2 = lift 0.30
  auto g1 = goalN(1);                                    // RetractToSafe goes back to the last commanded level
  EXPECT_NEAR(g1.tcp_position.point.y, -0.26, 1e-9);
  EXPECT_NEAR(g1.tcp_position.point.z, 0.2151 + 0.30, 1e-9);
  auto g2 = goalN(2);                                    // StepUp from level 0: lift 0.25
  EXPECT_NEAR(g2.tcp_position.point.z, 0.2151 + 0.25, 1e-9);
  EXPECT_EQ(t.rootBlackboard()->get<int>("zl"), 1);
  EXPECT_EQ(goalN(3).mode, MoveArm::Goal::LINE);
  EXPECT_NEAR(goalN(3).line_length_m, -0.030, 1e-9);
  EXPECT_NEAR(goalN(4).line_length_m, 0.030, 1e-9);
  auto g5 = goalN(5);                                    // pre-cut: 30 mm in front of the cut point, pitch from the plan
  EXPECT_EQ(g5.mode, MoveArm::Goal::POSE);
  EXPECT_EQ(g5.tcp_position.header.frame_id, "base_footprint");
  EXPECT_NEAR(g5.tcp_position.point.z, 0.4 - 0.030, 1e-9);
  EXPECT_NEAR(g5.pitch, -1.0471976, 1e-6);
  EXPECT_TRUE(waitFor([&]() {return fx.world->gripper->n_goals.load() >= 1;}, 1.0));   // shear opened with the pre-cut move
  {
    std::lock_guard<std::mutex> lk(fx.world->gripper->m);
    EXPECT_NEAR(fx.world->gripper->goals.back().command.position, 0.1745, 1e-9);
  }
}

TEST(ArmGeometry, StepUpIsClampedAtZMax)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<StepUp side=\"LEFT\" z_level=\"{zl}\"/>");
  t.rootBlackboard()->set<int>("zl", 3);
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  std::lock_guard<std::mutex> lk(fx.world->move_arm->m);
  EXPECT_NEAR(fx.world->move_arm->goals.at(0).tcp_position.point.z, 0.2151 + 0.35, 1e-9);
}

// student decision 2026-12-06: bands top -> bottom. StepDown goes one band lower (lift - z_step) and writes the new band index
TEST(ArmGeometry, StepDownGoesOneBandLower)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<StepDown side=\"LEFT\" z_level=\"{zl}\"/>");
  t.rootBlackboard()->set<int>("zl", 2);
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(t.rootBlackboard()->get<int>("zl"), 1);
  std::lock_guard<std::mutex> lk(fx.world->move_arm->m);
  EXPECT_NEAR(fx.world->move_arm->goals.at(0).tcp_position.point.z, 0.2151 + 0.25, 1e-9);   // band 1 = lift 0.25
  EXPECT_NEAR(fx.world->move_arm->goals.at(0).tcp_position.point.y, 0.26, 1e-9);
}

TEST(ArmGeometry, StepDownIsClampedAtBandZero)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<StepDown side=\"LEFT\" z_level=\"{zl}\"/>");
  t.rootBlackboard()->set<int>("zl", 0);
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(t.rootBlackboard()->get<int>("zl"), 0);
  std::lock_guard<std::mutex> lk(fx.world->move_arm->m);
  EXPECT_NEAR(fx.world->move_arm->goals.at(0).tcp_position.point.z, 0.2151 + 0.20, 1e-9);   // never below z_start
}

// ----------------------------------------------------------------------------------------------------------------------- A10
TEST(ArmNodes, RecoverRetractRefusesWhenUnhealthyAndLatchesOnFailure)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto s = fx.world->getSafety();
  s.estop = true; s.healthy = false;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto t = mk(fx, "<RecoverRetract side=\"LEFT\"/>");
  EXPECT_EQ(fx.run(t, 3.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->count(GOAL), 0);
  EXPECT_TRUE(fx.ctx->latch.isSet());
  fx.ctx->latch.clear();
  fx.world->setSafety(fx.world->safetyOk());
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  fx.world->move_arm->mode = Mode::ABORT;
  auto t2 = mk(fx, "<RecoverRetract side=\"LEFT\"/>");
  EXPECT_EQ(fx.run(t2, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(fx.ctx->latch.isSet());
}

// Phase 3 fix (live run p3a_try9 printed "FAULT: ."): an aborted MoveArm goal keeps move_arm_server's reason and writes it to @fault_reason
TEST(ArmNodes, AbortedMoveArmReasonReachesFaultReason)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->mode = Mode::ABORT;
  auto t = mk(fx, "<OrientArmToRow side=\"LEFT\"/>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::FAILURE);
  std::string reason;
  ASSERT_TRUE(t.rootBlackboard()->get("fault_reason", reason));
  EXPECT_NE(reason.find("OrientArmToRow"), std::string::npos) << reason;
  EXPECT_NE(reason.find("mock abort"), std::string::npos) << reason;
}

// ----------------------------------------------------------------------------------------------------------------------- A11
TEST(ArmNodes, RefineTargetAtStandoffGoalAndServoStoppedCheck)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<Sequence><MoveToPreCut cut_plan=\"{cut_plan}\"/><RefineTargetAtStandoff cut_plan=\"{cut_plan}\"/></Sequence>");
  EXPECT_EQ(fx.run(t, 6.0), BT::NodeStatus::SUCCESS);
  {
    std::lock_guard<std::mutex> lk(fx.world->align->m);
    const auto & g = fx.world->align->goals.at(0);
    EXPECT_NEAR(g.exit_tolerance_m, 0.0012f, 1e-7);      // student decision 6
    EXPECT_EQ(g.n_frames, 4);
    EXPECT_NEAR(g.max_total_correction_m, 0.006f, 1e-7);
  }
  EXPECT_NEAR(t.rootBlackboard()->get<CutPlan>("cut_plan").cut_point.pose.position.x, 0.501, 1e-6);   // refined in place
  EXPECT_EQ(fx.world->count(PAUSE), 1);                  // the aligner confirmed servo_stopped: no extra pause
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);

  fx.world->clearEvents();
  fx.world->align->fill = [](const greenhouse_interfaces::action::AlignAtStandoff::Goal & g, greenhouse_interfaces::action::AlignAtStandoff::Result & r) {
    r.aligned = true; r.final_cut_point = g.cut_point; r.servo_stopped = false;
  };
  auto t2 = mk(fx, "<Sequence><MoveToPreCut cut_plan=\"{cut_plan}\"/><RefineTargetAtStandoff cut_plan=\"{cut_plan}\"/></Sequence>");
  EXPECT_EQ(fx.run(t2, 6.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(fx.world->count(PAUSE), 2);                  // one from MoveToPreCut, one from the node itself
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);

  fx.world->align->fill = [](const greenhouse_interfaces::action::AlignAtStandoff::Goal &, greenhouse_interfaces::action::AlignAtStandoff::Result & r) {
    r.aligned = false; r.reason = 1; r.servo_stopped = true;
  };
  auto t3 = mk(fx, "<Sequence><MoveToPreCut cut_plan=\"{cut_plan}\"/><RefineTargetAtStandoff cut_plan=\"{cut_plan}\"/></Sequence>");
  EXPECT_EQ(fx.run(t3, 6.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

// ----------------------------------------------------------------------------------------------------------------------- A12
TEST(ArmNodes, ActuateShearReadsStalledAndReached)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->gripper->fill = [](const control_msgs::action::GripperCommand::Goal &, control_msgs::action::GripperCommand::Result & r) {
    r.reached_goal = true; r.stalled = false;
  };
  auto t2 = mk(fx, "<ActuateShear cut_timeout_s=\"3.0\"/>");
  EXPECT_EQ(fx.run(t2, 3.0), BT::NodeStatus::SUCCESS);
  fx.world->gripper->fill = [](const control_msgs::action::GripperCommand::Goal &, control_msgs::action::GripperCommand::Result & r) {
    r.reached_goal = false; r.stalled = false;
  };
  auto t3 = mk(fx, "<ActuateShear cut_timeout_s=\"3.0\"/>");
  EXPECT_EQ(fx.run(t3, 3.0), BT::NodeStatus::FAILURE);
  fx.world->gripper->mode = Mode::HOLD;                  // never answers: goal timeout cancels
  auto t4 = mk(fx, "<ActuateShear cut_timeout_s=\"0.4\"/>");
  EXPECT_EQ(fx.run(t4, 3.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(waitFor([&]() {return fx.world->gripper->n_cancels.load() == 1;}, 1.0));
}

// Review bug 6 (2026-12-22): jaws that stop on the stalk have NOT cut it.
namespace
{
using Grip = control_msgs::action::GripperCommand;
void jamOnClose(Fixture & fx, bool opens)
{
  fx.world->gripper->fill = [opens](const Grip::Goal & g, Grip::Result & r) {
    const bool closing = g.command.position < 0.05;
    r.position = closing ? 0.08 : (opens ? 0.1745 : 0.08); r.stalled = closing || !opens; r.reached_goal = !r.stalled;
  };
}
bool hasEvent(Fixture & fx, const std::string & n) {for (const auto & e : fx.ctx->events()) {if (e.name == n) {return true;}} return false;}
}  // namespace

// The jaws may still hold the plant after a jam, a cut timeout, a halt or an aborted goal. Whoever moves the arm next opens them first and waits for it.
TEST(ArmNodes, NoArmMotionWhileTheJawsMayHoldThePlant)
{
  for (const std::string how : {"jam", "timeout", "halt", "aborted"}) {
    SCOPED_TRACE(how);
    Fixture fx;
    ASSERT_TRUE(fx.ready);
    if (how == "jam") {jamOnClose(fx, true);} else {fx.world->gripper->mode = how == "aborted" ? Mode::ABORT : Mode::HOLD;}
    auto cut = mk(fx, "<ActuateShear cut_timeout_s=\"0.5\"/>");
    if (how == "halt") {
      ASSERT_TRUE(fx.tickUntil(cut, [&]() {return fx.world->gripper->n_goals.load() == 1;}, 3.0)); cut.haltTree();
    } else {EXPECT_EQ(fx.run(cut, 3.0), BT::NodeStatus::FAILURE);}
    EXPECT_FALSE(hasEvent(fx, "jaws_through")); EXPECT_EQ(hasEvent(fx, "shear_jammed"), how == "jam");
    EXPECT_FALSE(fx.ctx->latch.isSet());
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    if (how != "jam") {fx.world->gripper->mode = Mode::SUCCEED;}
    fx.world->gripper->delay_ms = 250;
    std::atomic<int> opened_before_goal{-1};
    auto t = mk(fx, "<RecoverRetract side=\"LEFT\"/>");
    const int done0 = fx.world->gripper->n_done.load();
    ASSERT_TRUE(fx.tickUntil(t, [&]() {if (fx.world->move_arm->n_goals.load() == 1) {opened_before_goal = fx.world->gripper->n_done.load() - done0; return true;} return false;}, 4.0));
    EXPECT_EQ(opened_before_goal.load(), 1) << "the opening has finished before the arm goal is sent";
    {std::lock_guard<std::mutex> lk(fx.world->gripper->m); EXPECT_NEAR(fx.world->gripper->goals.back().command.position, 0.1745, 1e-9);}
    EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
    EXPECT_FALSE(fx.ctx->latch.isSet()) << "the jaws are free: the leaf is skipped, the mission goes on";
  }
}

// Amendment 30 (2026-12-22): 159 closes that cut a leaf took 1.02 s or more, 13 empty ones 0.17 s or less (simulation).
TEST(ArmNodes, AFastCloseHadNothingBetweenTheJaws)
{
  struct Case {double limit; int close_ms; const char * load; BT::NodeStatus next;};
  for (const auto & c : {Case{0.5, 50, "empty", BT::NodeStatus::FAILURE}, Case{0.5, 800, "cut", BT::NodeStatus::SUCCESS},
      Case{0.0, 50, "unknown", BT::NodeStatus::SUCCESS}})                       // real robot: no sensor, no decision
  {
    SCOPED_TRACE(c.load);
    Fixture fx;
    ASSERT_TRUE(fx.ready);
    fx.ctx->p.shear_empty_close_s = c.limit;
    fx.world->gripper->delay_ms = c.close_ms;
    auto t = mk(fx, "<Sequence><ActuateShear cut_timeout_s=\"3.0\" load=\"{load}\"/><ShearNotEmpty load=\"{load}\"/></Sequence>");
    EXPECT_EQ(fx.run(t, 5.0), c.next);
    EXPECT_TRUE(hasEvent(fx, "jaws_through")) << "the jaws closed: the arm may retract; " << told(fx);
    std::string said;
    for (const auto & e : fx.ctx->events()) {if (e.name == "shear_load") {said = e.detail;}}
    EXPECT_EQ(said.rfind(c.load, 0), 0u) << said;
    EXPECT_FALSE(fx.ctx->latch.isSet());
  }
}

TEST(ArmNodes, LookPoseAfterTheCutAsksForTheViewThatShowedTheStalk)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  std::vector<int> modes;
  auto keep = fx.world->look_pose->handler;
  fx.world->look_pose->handler = [&modes, keep](const gi::srv::GetLookPose::Request & q, gi::srv::GetLookPose::Response & r) {modes.push_back(q.mode); keep(q, r);};
  auto a = mk(fx, "<MoveToLookPose leaf=\"leaf0\"/>");
  EXPECT_EQ(fx.run(a, 5.0), BT::NodeStatus::SUCCESS);
  auto b = mk(fx, "<MoveToLookPose leaf=\"leaf0\" after_cut=\"true\"/>");
  EXPECT_EQ(fx.run(b, 5.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(modes, (std::vector<int>{0, 3}));
}

TEST(ArmNodes, JawsThatDoNotOpenAreASafeStop)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  jamOnClose(fx, false);
  auto cut = mk(fx, "<ActuateShear cut_timeout_s=\"3.0\"/>");
  EXPECT_EQ(fx.run(cut, 5.0), BT::NodeStatus::FAILURE);
  auto t = mk(fx, "<RecoverRetract side=\"LEFT\"/>");
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->count(GOAL), 0) << "the arm must not pull on a plant it still holds";
  EXPECT_TRUE(fx.ctx->latch.isSet()); EXPECT_NE(fx.ctx->latch.reason().find("jaws"), std::string::npos) << fx.ctx->latch.reason();
}

TEST(ArmNodes, HomingOpensJawsThatMayHoldThePlant)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  jamOnClose(fx, true);
  auto cut = mk(fx, "<ActuateShear cut_timeout_s=\"3.0\"/>");
  EXPECT_EQ(fx.run(cut, 5.0), BT::NodeStatus::FAILURE);
  fx.world->gripper->delay_ms = 250;
  auto t = mk(fx, "<HomeArmIfNeeded needs_homing=\"{needs_homing}\"/>");
  t.rootBlackboard()->set<bool>("needs_homing", true);
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.world->nModes() >= 1;}, 3.0));
  EXPECT_EQ(fx.world->gripper->n_done.load(), 2) << "homing is a blind sweep: the jaws are open before it starts";
  EXPECT_EQ(fx.world->modesCopy().front(), 3);
}

// The approach drives the blades around the stalk: with closed jaws they would push it away or hit it.
TEST(ArmNodes, ApproachOnlyWithOpenJaws)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->gripper->fill = [](const Grip::Goal &, Grip::Result & r) {r.reached_goal = false; r.stalled = true;};   // the shear does not open
  auto t = mk(fx, "<CartesianApproach cut_plan=\"{cut_plan}\"/>");
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.world->count(GOAL), 0);
  EXPECT_FALSE(fx.ctx->latch.isSet()) << "nothing is held: this leaf is skipped";
  fx.world->gripper->fill = [](const Grip::Goal &, Grip::Result & r) {r.reached_goal = true;};
  auto ok = mk(fx, "<Sequence><MoveToPreCut cut_plan=\"{cut_plan}\"/><CartesianApproach cut_plan=\"{cut_plan}\"/></Sequence>");
  const int g0 = fx.world->gripper->n_goals.load();
  EXPECT_EQ(fx.run(ok, 6.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(fx.world->gripper->n_goals.load() - g0, 1) << "opened once, during the move to the pre-cut pose: no extra time";
}

// ------------------------------------------------------------------------------------------------- review 2026-12-22, N8 and the stale wait timer
TEST(ArmNodes, ArmGoalThatTimedOutKeepsTheArmUntilItHasEnded)
{
  greenhouse_bt::BtParams p;
  p.arm_goal_timeout_s = 0.5;
  Fixture fx(p);
  ASSERT_TRUE(fx.ready);
  fx.world->move_arm->mode = Mode::IGNORE_CANCEL;                  // the server goes on moving although the goal was cancelled
  auto t = mk(fx, "<StowArm/>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Cancelling) << "the old goal may still be moving the arm";
  fx.world->move_arm->release = true;
  EXPECT_TRUE(waitFor([&]() {return fx.ctx->arm.state() == ArmState::Idle;}, 2.0));
}

TEST(ArmNodes, RefineWaitsForACancelledMotionEveryTime)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = mk(fx, "<RefineTargetAtStandoff cut_plan=\"{cut_plan}\"/>");
  for (int round = 0; round < 2; ++round) {                         // the second wait must not inherit the clock of the first
    fx.ctx->arm.setAtPreCut(true);
    const auto g = fx.ctx->arm.acquireServo(); ASSERT_TRUE(g.ok); fx.ctx->arm.markCancelling(g.token);
    for (int i = 0; i < 10; ++i) {EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING) << "round " << round; std::this_thread::sleep_for(std::chrono::milliseconds(10));}
    fx.ctx->arm.release(g.token);
    EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::SUCCESS) << "round " << round;
    EXPECT_FALSE(fx.ctx->latch.isSet()) << fx.ctx->latch.reason();
    std::this_thread::sleep_for(std::chrono::milliseconds(700));     // longer than cancel_wait_ms
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
