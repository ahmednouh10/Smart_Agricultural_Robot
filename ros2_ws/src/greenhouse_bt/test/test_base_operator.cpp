// PHASE2_TESTS_B.md B1..B6: chassis hold, operator gates, drive, perception nodes, small nodes.
#include <gtest/gtest.h>

#include <cctype>
#include <limits>

#include "mock_world.hpp"

using namespace gbt_test;
using greenhouse_bt::ArmState;

// ----------------------------------------------------------------------------------------------------------------------- B1
TEST(HoldChassis, PublishesLockAndExplicitZeroAt10Hz)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<HoldChassis wait_settled=\"true\" settle_ms=\"200\" hold_v_mps=\"0.005\" timeout_s=\"2.0\"/>");
  const auto t0 = Clock::now();
  EXPECT_EQ(fx.run(t, 3.0), BT::NodeStatus::SUCCESS);
  EXPECT_GE(msSince(t0), 190.0);                         // not before settle_ms
  const auto w0 = Clock::now();
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  const int zeros = fx.world->zeroMsgsSince(w0, true);
  const int locks = fx.world->lockMsgsSince(w0, true);
  EXPECT_GE(zeros, 8);
  EXPECT_LE(zeros, 12);
  EXPECT_GE(locks, 8);
  EXPECT_LE(locks, 12);
  EXPECT_EQ(fx.world->zeroMsgsSince(w0, false), 0);      // never a non-zero Twist
  EXPECT_EQ(fx.world->lockMsgsSince(w0, false), 0);
}

TEST(HoldChassis, MovingBaseFailsAndHaltKeepsTheLock)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->odom_speed = 0.2;
  auto t = fx.make("<HoldChassis wait_settled=\"true\" settle_ms=\"100\" timeout_s=\"0.6\"/>");
  EXPECT_EQ(fx.run(t, 3.0), BT::NodeStatus::FAILURE);
  auto t2 = fx.make("<HoldChassis wait_settled=\"true\" settle_ms=\"100\" timeout_s=\"5.0\"/>");
  t2.tickOnce();
  t2.haltTree();
  EXPECT_TRUE(fx.ctx->lockValue());
  EXPECT_TRUE(fx.ctx->zeroHoldValue());
}

TEST(HoldChassis, ReleaseStopsTheZeroTwistAndLockIsFalse)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<ReleaseChassis/>");
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::SUCCESS);
  const auto t0 = Clock::now();
  ASSERT_TRUE(waitFor([&]() {return fx.world->lockMsgsSince(t0, false) >= 1;}, 1.0));
  const auto w = Clock::now() + std::chrono::milliseconds(300);
  std::this_thread::sleep_for(std::chrono::milliseconds(300 + 600));
  EXPECT_EQ(fx.world->zeroMsgsSince(w, true), 0);
  EXPECT_EQ(fx.world->lockMsgsSince(w, true), 0);
  // HoldChassis(wait_settled=false) engages again at once
  auto h = fx.make("<HoldChassis wait_settled=\"false\"/>");
  EXPECT_EQ(h.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(fx.ctx->lockValue());
}

// ----------------------------------------------------------------------------------------------------------------------- B2
TEST(OperatorAck, GateSemantics)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto off = fx.make("<WaitForOperatorAck purpose=\"clear_to_drive\" enabled=\"false\"/>");
  EXPECT_EQ(off.tickOnce(), BT::NodeStatus::SUCCESS);

  fx.world->say("ack");                                  // an ack sent BEFORE the node started must not count
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  auto t = fx.make("<WaitForOperatorAck purpose=\"clear_to_drive\" enabled=\"true\"/>");
  EXPECT_EQ(fx.run(t, 0.5), BT::NodeStatus::RUNNING);
  EXPECT_TRUE(fx.ctx->lockValue());                      // clear_to_drive does not release the lock
  fx.world->say("ack");
  EXPECT_EQ(fx.run(t, 2.0), BT::NodeStatus::SUCCESS);

  // ack while the E-stop is pressed: stays RUNNING until the hardware is OK
  auto s = fx.world->safetyOk();
  s.estop = true; s.healthy = false;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto t2 = fx.make("<WaitForOperatorAck purpose=\"clear_to_drive\" enabled=\"true\"/>");
  t2.tickOnce();
  fx.world->say("ack");
  EXPECT_EQ(fx.run(t2, 0.6), BT::NodeStatus::RUNNING);
  fx.world->setSafety(fx.world->safetyOk());
  EXPECT_EQ(fx.run(t2, 2.0), BT::NodeStatus::SUCCESS);
}

TEST(OperatorAck, StartRowReleasesTheLockAndNamesTheBlindSweep)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<WaitForOperatorAck purpose=\"start_row\" needs_homing=\"{needs_homing}\"/>");
  t.rootBlackboard()->set<bool>("needs_homing", true);
  t.tickOnce();
  EXPECT_FALSE(fx.ctx->lockValue());                     // the operator aligns with teleop
  ASSERT_TRUE(waitFor([&]() {return !fx.world->statusTexts().empty();}, 1.0));
  bool blind = false;
  for (const auto & s : fx.world->statusTexts()) {std::string l = s; for (auto & c : l) {c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));} if (l.find("blind") != std::string::npos && l.find("sweep") != std::string::npos) {blind = true;}}
  EXPECT_TRUE(blind);
}

TEST(OperatorAck, PromptIsRepeatedWhileWaiting)
{
  // Regression (live run p3_valid1, 2026-12-07): the START ROW prompt was sent once on the volatile /bt/status before the operator's
  // subscription had matched, so the operator never acked and the row never started. While waiting, the prompt is re-sent every 5 s.
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<WaitForOperatorAck purpose=\"clear_to_drive\" enabled=\"true\"/>");
  EXPECT_EQ(fx.run(t, 6.5), BT::NodeStatus::RUNNING);
  int n = 0;
  for (const auto & s : fx.world->statusTexts()) {if (s.rfind("CLEAR TO DRIVE", 0) == 0) {++n;}}
  EXPECT_GE(n, 2) << "the pending prompt must be re-sent while no ack has arrived";
  fx.world->say("ack");
  EXPECT_EQ(fx.run(t, 2.0), BT::NodeStatus::SUCCESS);
}

// ----------------------------------------------------------------------------------------------------------------------- B3
TEST(DriveSegmentNode, ResultMappingAndHalt)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<DriveSegment distance_m=\"1.8\" max_speed_mps=\"0.2\" timeout_s=\"30\"/>");
  EXPECT_EQ(fx.run(t, 3.0), BT::NodeStatus::SUCCESS);
  {
    std::lock_guard<std::mutex> lk(fx.world->drive->m);
    EXPECT_NEAR(fx.world->drive->goals.at(0).distance_m, 1.8f, 1e-6);
    EXPECT_NEAR(fx.world->drive->goals.at(0).max_speed_mps, 0.2f, 1e-6);
  }
  fx.world->drive->mode = Mode::ABORT;
  auto t2 = fx.make("<DriveSegment distance_m=\"1.8\"/>");
  EXPECT_EQ(fx.run(t2, 3.0), BT::NodeStatus::FAILURE);
  fx.world->drive->mode = Mode::REJECT;
  auto t3 = fx.make("<DriveSegment distance_m=\"1.8\"/>");
  EXPECT_EQ(fx.run(t3, 3.0), BT::NodeStatus::FAILURE);
  fx.world->drive->mode = Mode::HOLD;
  auto t4 = fx.make("<DriveSegment distance_m=\"1.8\"/>");
  ASSERT_TRUE(fx.tickUntil(t4, [&]() {return fx.world->drive->n_goals.load() == 3;}, 3.0));
  for (int i = 0; i < 5; ++i) {t4.tickOnce(); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  t4.haltTree();
  ASSERT_TRUE(waitFor([&]() {return fx.world->drive->n_cancels.load() == 1;}, 2.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(fx.world->drive->n_cancels.load(), 1);
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

// ----------------------------------------------------------------------------------------------------------------------- B4
TEST(OperatorReset, ClearsFaultEnablesAndSetsNeedsHoming)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.ctx->arm.halt();
  fx.ctx->latch.raise("x");
  auto s = fx.world->safetyOk();
  s.fault = true; s.healthy = false;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto t = fx.make("<WaitForOperatorReset needs_homing=\"{needs_homing}\"/>");
  EXPECT_EQ(fx.run(t, 0.5), BT::NodeStatus::RUNNING);    // no reset command yet
  EXPECT_EQ(fx.world->nModes(), 0);
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing"));
  fx.world->say("reset");
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.world->nModes() >= 1;}, 2.0));
  EXPECT_EQ(fx.world->modesCopy().front(), 5);           // CLEAR_FAULT first
  s.fault = false; s.enabled = false;
  fx.world->setSafety(s);
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.world->nModes() >= 2;}, 2.0));
  EXPECT_EQ(fx.world->modesCopy()[1], 1);                // then ENABLE
  EXPECT_TRUE(fx.ctx->latch.isSet());                    // not cleared before the hardware is OK
  s.enabled = true; s.healthy = true;
  fx.world->setSafety(s);
  EXPECT_EQ(fx.run(t, 2.0), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(fx.ctx->latch.isSet());
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
}

TEST(OperatorReset, StaysWhileTheEstopIsStillPressed)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto s = fx.world->safetyOk();
  s.estop = true; s.healthy = false;
  fx.world->setSafety(s);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto t = fx.make("<WaitForOperatorReset needs_homing=\"{needs_homing}\"/>");
  t.tickOnce();
  fx.world->say("reset");
  EXPECT_EQ(fx.run(t, 0.8), BT::NodeStatus::RUNNING);
}

// ----------------------------------------------------------------------------------------------------------------------- B5
TEST(PerceptionNodes, LeavesConfirmVerifyInspect)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 1;
  auto t = fx.make("<Sequence><HasInfectedLeaf side=\"LEFT\" z_level=\"1\" leaf=\"{leaf}\"/><CloseUpConfirm leaf=\"{leaf}\" cut_plan=\"{cp}\"/></Sequence>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(t.rootBlackboard()->get<std::string>("leaf"), "leaf0");
  EXPECT_TRUE(t.rootBlackboard()->get<greenhouse_bt::CutPlan>("cp").valid);
  EXPECT_EQ(fx.world->last_refine_mode.load(), 0);
  auto none = fx.make("<HasInfectedLeaf side=\"LEFT\" z_level=\"1\" leaf=\"{leaf}\"/>");
  EXPECT_EQ(fx.run(none, 3.0), BT::NodeStatus::FAILURE);
  fx.world->leaves_left = 1;
  auto r = fx.make("<Sequence><HasRetryLeaf leaf=\"{leaf}\" leaf_side=\"{ls}\"/><CloseUpConfirm leaf=\"{leaf}\" mode=\"backup\" cut_plan=\"{cp}\"/></Sequence>");
  EXPECT_EQ(fx.run(r, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(r.rootBlackboard()->get<std::string>("ls"), "LEFT");
  EXPECT_EQ(fx.world->last_refine_mode.load(), 1);
  // refine failure -> FAILURE
  fx.world->n_refine_ok = 0;
  fx.world->leaves_left = 1;
  auto f = fx.make("<Sequence><HasInfectedLeaf side=\"LEFT\" z_level=\"1\" leaf=\"{leaf}\"/><CloseUpConfirm leaf=\"{leaf}\" cut_plan=\"{cp}\"/></Sequence>");
  EXPECT_EQ(fx.run(f, 4.0), BT::NodeStatus::FAILURE);
  // verify detached
  fx.world->leaves_left = 1;
  auto v = fx.make("<Sequence><HasInfectedLeaf side=\"LEFT\" z_level=\"1\" leaf=\"{leaf}\"/><VerifyDetached leaf=\"{leaf}\"/></Sequence>");
  EXPECT_EQ(fx.run(v, 4.0), BT::NodeStatus::SUCCESS);
  fx.world->verify_detached = false;
  fx.world->leaves_left = 1;
  auto v2 = fx.make("<Sequence><HasInfectedLeaf side=\"LEFT\" z_level=\"1\" leaf=\"{leaf}\"/><VerifyDetached leaf=\"{leaf}\"/></Sequence>");
  EXPECT_EQ(fx.run(v2, 4.0), BT::NodeStatus::FAILURE);
  // inspect
  auto i = fx.make("<InspectWindow side=\"RIGHT\" z_level=\"2\" k_frames=\"5\" min_hits=\"3\" timeout_s=\"3.0\" n_confirmed=\"{nc}\"/>");
  EXPECT_EQ(fx.run(i, 4.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(i.rootBlackboard()->get<int>("nc"), 1);
  std::lock_guard<std::mutex> lk(fx.world->inspect->m);
  EXPECT_EQ(fx.world->inspect->goals.at(0).side, "right");
  EXPECT_EQ(fx.world->inspect->goals.at(0).z_level, 2);
}

TEST(PerceptionNodes, RequeueBlacklistClearOctomapAndSprayStubs)
{
  greenhouse_bt::BtParams p;
  p.server_wait_ms = 600;
  Fixture fx(p);
  ASSERT_TRUE(fx.ready);
  auto q = fx.make("<RequeueBlacklisted n_retry=\"{n}\"/>");
  EXPECT_EQ(fx.run(q, 3.0), BT::NodeStatus::FAILURE);    // 0 requeued
  fx.world->requeue->handler = [](const greenhouse_interfaces::srv::RequeueBlacklisted::Request &, greenhouse_interfaces::srv::RequeueBlacklisted::Response & r) {r.n_requeued = 2;};
  auto q2 = fx.make("<RequeueBlacklisted n_retry=\"{n}\"/>");
  EXPECT_EQ(fx.run(q2, 3.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(q2.rootBlackboard()->get<int>("n"), 2);
  auto b = fx.make("<BlacklistTarget leaf=\"leaf7\" reason=\"cut failed\"/>");
  EXPECT_EQ(b.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(waitFor([&]() {return fx.world->count("blacklist:leaf7") == 1;}, 1.0));
  auto c = fx.make("<ClearOctomap timeout_s=\"1.0\"/>");
  EXPECT_EQ(fx.run(c, 3.0), BT::NodeStatus::SUCCESS);
  fx.world->clear_octomap->disable();
  fx.world->blacklist->disable();
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  auto c2 = fx.make("<ClearOctomap timeout_s=\"1.0\"/>");
  EXPECT_EQ(fx.run(c2, 3.0), BT::NodeStatus::FAILURE);   // a stale map is a fault: conservative
  auto b2 = fx.make("<BlacklistTarget leaf=\"leaf8\" reason=\"x\"/>");
  EXPECT_EQ(b2.tickOnce(), BT::NodeStatus::SUCCESS);     // a lost call is logged, the loop moves on
  auto sp = fx.make("<Sequence><SelectPesticide pesticide_id=\"{pid}\"/><AimSprayer pesticide_id=\"{pid}\"/><Spray pesticide_id=\"{pid}\"/><CloseAllValves/></Sequence>");
  EXPECT_EQ(sp.tickOnce(), BT::NodeStatus::SUCCESS);     // disabled stubs
}

// ----------------------------------------------------------------------------------------------------- review 2026-12-22: N7, N4, N5, low battery
TEST(PerceptionNodes, ASilentGatewayIsAFaultNotAnEmptyBand)
{
  greenhouse_bt::BtParams p;
  p.server_wait_ms = 600; p.look_timeout_ms = 500;
  for (const std::string id : {"HasInfectedLeaf side=\"LEFT\" z_level=\"1\" leaf=\"{leaf}\"", "HasRetryLeaf leaf=\"{leaf}\" leaf_side=\"{ls}\""}) {
    SCOPED_TRACE(id);
    Fixture fx(p);
    ASSERT_TRUE(fx.ready);
    fx.world->leaves_left = 0;
    auto none = fx.make("<" + id + "/>");
    EXPECT_EQ(fx.run(none, 3.0), BT::NodeStatus::FAILURE); EXPECT_FALSE(fx.ctx->latch.isSet()) << "no leaf left is a normal answer";
    fx.world->next_target->disable();
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    auto dead = fx.make("<" + id + "/>");
    EXPECT_EQ(fx.run(dead, 4.0), BT::NodeStatus::FAILURE);
    EXPECT_TRUE(fx.ctx->latch.isSet()) << "otherwise the robot drives on and reports sick plants as done";
    EXPECT_NE(fx.ctx->latch.reason().find("perception"), std::string::npos) << fx.ctx->latch.reason();
  }
}

TEST(PerceptionNodes, NextLeafWaitsAsLongAsTheCameraModeAllows)
{
  greenhouse_bt::BtParams p;
  p.look_timeout_ms = 6000;                                 // camera mode: the gateway may still be busy with a picture (real_c10 lost all its retries after 2 s)
  Fixture fx(p);
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 1; fx.world->next_target->delay_ms = 2600;
  auto t = fx.make("<HasInfectedLeaf side=\"LEFT\" z_level=\"1\" leaf=\"{leaf}\"/>");
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::SUCCESS);
}

TEST(Events, AreValidJsonWithFullTimes)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  std::mutex m; std::vector<std::string> got;
  auto sub = fx.world->node->create_subscription<std_msgs::msg::String>("/bt/events", 100, [&](std_msgs::msg::String::ConstSharedPtr s) {std::lock_guard<std::mutex> lk(m); got.push_back(s->data);});
  ASSERT_TRUE(waitFor([&]() {return fx.ctx->node->count_subscribers("/bt/events") >= 1;}, 3.0)); std::this_thread::sleep_for(std::chrono::milliseconds(200));
  fx.ctx->emit("probe", "a \"quoted\" path C:\\x\nnext line");
  ASSERT_TRUE(waitFor([&]() {std::lock_guard<std::mutex> lk(m); return !got.empty();}, 2.0));
  std::lock_guard<std::mutex> lk(m); const std::string & j = got.back(); const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  EXPECT_NE(j.find("a \\\"quoted\\\" path C:\\\\x\\nnext line"), std::string::npos) << j;
  EXPECT_NEAR(std::stod(j.substr(j.find("\"t_wall\":") + 9)), now, 5.0) << j;                  // six digits gave steps of 10 000 s
  EXPECT_NE(j.find('.', j.find("\"t_ros\":")), std::string::npos) << j;
}

TEST(Operator, StartRowPromptNamesTheStationToContinueAt)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<WaitForOperatorAck purpose=\"start_row\" station_index=\"{station_index}\"/>");
  t.rootBlackboard()->set<int>("station_index", 2);
  EXPECT_EQ(t.tickOnce(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(waitFor([&]() {return !fx.world->statusTexts().empty();}, 2.0));
  const auto x = fx.world->statusTexts().back();
  EXPECT_EQ(x.rfind("START ROW", 0), 0u); EXPECT_NE(x.find("station 3"), std::string::npos) << x; EXPECT_EQ(x.find("first station"), std::string::npos) << x;
}

TEST(SmallNodes, BatteryLowForAWhileIsAFaultAndUnknownIsNot)
{
  greenhouse_bt::BtParams p;
  p.battery_min_v = 11.0; p.battery_low_s = 0.4;
  Fixture fx(p);
  ASSERT_TRUE(fx.ready);
  auto say = [&](float v) {auto s = fx.world->getSafety(); s.battery_v = v; fx.world->setSafety(s);};
  auto ok = [&]() {auto t = fx.make("<BatteryOk/>"); return t.tickOnce() == BT::NodeStatus::SUCCESS;};
  auto wait = [](int ms) {std::this_thread::sleep_for(std::chrono::milliseconds(ms));};
  for (float v : {12.0f, std::numeric_limits<float>::quiet_NaN(), 0.0f}) {say(v); wait(700); EXPECT_TRUE(ok()) << v;}   // good, not measured, not measured
  say(10.0f); wait(150); EXPECT_TRUE(ok()) << "a short dip (motor start) is not a low battery";
  say(12.0f); wait(150); say(10.0f); wait(150); EXPECT_TRUE(ok()); EXPECT_FALSE(fx.ctx->latch.isSet());
  wait(600); EXPECT_FALSE(ok()); EXPECT_TRUE(fx.ctx->latch.isSet()); EXPECT_NE(fx.ctx->latch.reason().find("battery"), std::string::npos) << fx.ctx->latch.reason();
}

TEST(PerceptionNodes, SprayStubsFailWhenEnabledWithoutHardware)
{
  greenhouse_bt::BtParams p;
  p.spray_enabled = true;
  Fixture fx(p);
  ASSERT_TRUE(fx.ready);
  auto sp = fx.make("<Spray pesticide_id=\"0\"/>");
  EXPECT_EQ(sp.tickOnce(), BT::NodeStatus::FAILURE);
}

// ----------------------------------------------------------------------------------------------------------------------- B6
TEST(SmallNodes, SettleHandBackStowedRowEnd)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  const auto t0 = Clock::now();
  auto s = fx.make("<SettlePose settle_ms=\"300\" timeout_s=\"2.0\"/>");
  EXPECT_EQ(fx.run(s, 3.0), BT::NodeStatus::SUCCESS);
  EXPECT_GE(msSince(t0), 290.0);
  fx.world->joint_speed = 0.5;
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto s2 = fx.make("<SettlePose settle_ms=\"300\" timeout_s=\"0.5\"/>");
  EXPECT_EQ(fx.run(s2, 3.0), BT::NodeStatus::FAILURE);
  fx.world->joint_speed = 0.0;

  auto h = fx.make("<HandBackToOperator summary=\"row complete\" wait_for_ack=\"false\"/>");
  EXPECT_EQ(h.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(fx.ctx->lockValue());
  auto h2 = fx.make("<HandBackToOperator summary=\"drive failed\" wait_for_ack=\"true\"/>");
  EXPECT_EQ(fx.run(h2, 0.4), BT::NodeStatus::RUNNING);
  fx.world->say("aligned");
  EXPECT_EQ(fx.run(h2, 2.0), BT::NodeStatus::SUCCESS);
  auto h3 = fx.make("<HandBackToOperator summary=\"drive failed\" wait_for_ack=\"true\"/>");
  h3.tickOnce();
  fx.world->say("abort");
  EXPECT_EQ(fx.run(h3, 2.0), BT::NodeStatus::FAILURE);

  auto st = fx.make("<IsArmStowed tol_m=\"0.002\" tol_deg=\"1.0\"/>");
  EXPECT_EQ(st.tickOnce(), BT::NodeStatus::SUCCESS);
  fx.world->joint_pos[0] = 0.003;                        // 3 mm lift error
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(st.tickOnce(), BT::NodeStatus::FAILURE);
  fx.world->joint_pos[0] = 0.001;
  fx.world->joint_pos[1] = 1.4 + 0.5 * M_PI / 180.0;     // 0.5 deg
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(st.tickOnce(), BT::NodeStatus::SUCCESS);
  fx.world->joint_pos[1] = 1.4 + 1.5 * M_PI / 180.0;     // 1.5 deg
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(st.tickOnce(), BT::NodeStatus::FAILURE);

  auto re = fx.make("<RowEndReached station_index=\"0\" n_stations=\"1\" row_end=\"{re}\"/>");
  EXPECT_EQ(re.tickOnce(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(re.rootBlackboard()->get<bool>("re"));
  auto re2 = fx.make("<RowEndReached station_index=\"0\" n_stations=\"3\" row_end=\"{re}\"/>");
  EXPECT_EQ(re2.tickOnce(), BT::NodeStatus::FAILURE);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
