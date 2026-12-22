#include <cctype>
// Pure logic tests (PHASE2_TESTS_B.md L1..L6): no ROS node, no executor.
#include <gtest/gtest.h>

#include <cmath>

#include "greenhouse_bt/acm_utils.hpp"
#include "greenhouse_bt/arm_ownership.hpp"
#include "greenhouse_bt/bt_context.hpp"
#include "greenhouse_bt/cut_plan.hpp"
#include "greenhouse_bt/executor_setup.hpp"
#include "greenhouse_bt/nodes.hpp"

using namespace greenhouse_bt;

// ------------------------------------------------------------------------------------------------ L1
TEST(ArmOwnership, LegalTransitions)
{
  ArmOwnership a;
  EXPECT_EQ(a.state(), ArmState::Idle);
  auto g = a.acquirePlanned();
  ASSERT_TRUE(g.ok);
  EXPECT_EQ(a.state(), ArmState::PlannedMotion);
  EXPECT_TRUE(a.release(g.token));
  EXPECT_EQ(a.state(), ArmState::Idle);

  g = a.acquireHoming();
  ASSERT_TRUE(g.ok);
  EXPECT_EQ(a.state(), ArmState::Homing);
  EXPECT_TRUE(a.release(g.token));

  a.setAtPreCut(true);
  g = a.acquireServo();
  ASSERT_TRUE(g.ok);
  EXPECT_EQ(a.state(), ArmState::ServoActive);
  EXPECT_TRUE(a.release(g.token));

  g = a.acquirePlanned();
  ASSERT_TRUE(g.ok);
  EXPECT_TRUE(a.markCancelling(g.token));
  EXPECT_EQ(a.state(), ArmState::Cancelling);
  EXPECT_TRUE(a.release(g.token));
  EXPECT_EQ(a.state(), ArmState::Idle);

  a.halt();
  EXPECT_EQ(a.state(), ArmState::Halted);
  EXPECT_TRUE(a.resetFromHalted());
  EXPECT_EQ(a.state(), ArmState::Idle);
}

TEST(ArmOwnership, IllegalTransitionsAreDenied)
{
  {
    ArmOwnership a;
    ASSERT_TRUE(a.acquirePlanned().ok);
    auto g = a.acquirePlanned();                       // Planned -> Planned
    EXPECT_FALSE(g.ok);
    EXPECT_FALSE(g.why.empty());
    a.setAtPreCut(true);
    EXPECT_FALSE(a.acquireServo().ok);                 // Planned -> Servo (must pass Idle)
    EXPECT_FALSE(a.acquireHoming().ok);
  }
  {
    ArmOwnership a;
    a.setAtPreCut(true);
    auto s = a.acquireServo();
    ASSERT_TRUE(s.ok);
    EXPECT_FALSE(a.acquirePlanned().ok);               // Servo -> Planned
    EXPECT_FALSE(a.acquireServo().ok);
  }
  {
    ArmOwnership a;
    EXPECT_FALSE(a.acquireServo().ok);                 // Servo without at_precut
    ASSERT_TRUE(a.acquirePlanned().ok);                // clears at_precut
  }
  {
    ArmOwnership a;
    a.halt();
    EXPECT_FALSE(a.acquirePlanned().ok);               // Halted -> Planned
    EXPECT_FALSE(a.acquireHoming().ok);                // only the operator reset leaves Halted
    EXPECT_TRUE(a.resetFromHalted());
  }
  {
    ArmOwnership a;
    ASSERT_TRUE(a.acquireHoming().ok);
    EXPECT_FALSE(a.acquirePlanned().ok);               // Homing -> Planned
  }
  {
    ArmOwnership a;
    auto g = a.acquirePlanned();
    a.markCancelling(g.token);
    auto h = a.acquirePlanned();                       // Cancelling -> Planned: ask again, not a violation
    EXPECT_FALSE(h.ok);
    EXPECT_TRUE(h.retry);
  }
  {
    ArmOwnership a;
    EXPECT_FALSE(a.resetFromHalted());                 // only Halted can be reset
    EXPECT_FALSE(a.release(0));
    EXPECT_FALSE(a.release(99));
  }
}

TEST(ArmOwnership, StaleTokensAreIgnoredAndAtPreCutIsCleared)
{
  ArmOwnership a;
  auto g1 = a.acquirePlanned();
  a.halt();                                            // SafeStop invalidates the token
  EXPECT_FALSE(a.release(g1.token));
  EXPECT_EQ(a.state(), ArmState::Halted);
  a.resetFromHalted();
  auto g2 = a.acquirePlanned();
  EXPECT_FALSE(a.release(g1.token));                   // the old owner cannot release the new one
  EXPECT_EQ(a.state(), ArmState::PlannedMotion);
  EXPECT_TRUE(a.release(g2.token));
  a.setAtPreCut(true);
  ASSERT_TRUE(a.acquirePlanned().ok);
  EXPECT_FALSE(a.atPreCut());                          // any other motion start clears it
}

// ------------------------------------------------------------------------------------------------ L2
namespace
{
moveit_msgs::msg::AllowedCollisionMatrix baseAcm()
{
  moveit_msgs::msg::AllowedCollisionMatrix m;
  m.entry_names = {"a", "b", "right_blade_link", "left_blade_link"};
  m.entry_values.resize(4);
  for (auto & r : m.entry_values) {r.enabled.assign(4, false);}
  m.entry_values[0].enabled[1] = m.entry_values[1].enabled[0] = true;
  return m;
}
}  // namespace

TEST(Acm, SetKeepsOthersAndRestoreEqualsOriginal)
{
  const auto original = baseAcm();
  auto mod = original;
  setAllowed(mod, kOctomapName, {"right_blade_link", "left_blade_link"}, true);
  EXPECT_EQ(mod.entry_names.size(), 5u);
  auto open = allowedAgainst(mod, kOctomapName);
  ASSERT_EQ(open.size(), 2u);
  EXPECT_TRUE(mod.entry_values[0].enabled[1]);          // a<->b untouched
  EXPECT_TRUE(sameMatrix(original, baseAcm()));         // the saved copy was not changed by editing the copy
  EXPECT_FALSE(sameMatrix(original, mod));
  // restore = send the saved original: equal by construction, and no octomap entry is true
  EXPECT_TRUE(allowedAgainst(original, kOctomapName).empty());
  clearAllowed(mod, kOctomapName);
  EXPECT_TRUE(allowedAgainst(mod, kOctomapName).empty());
}

TEST(Acm, FindsColumnOnlyAndDefaultEntries)
{
  auto m = baseAcm();
  setAllowed(m, kOctomapName, {"a"}, true);
  // break the symmetry: keep only the column entry (row of a -> octomap)
  const std::size_t oi = m.entry_names.size() - 1;
  m.entry_values[oi].enabled[0] = false;
  auto found = allowedAgainst(m, kOctomapName);
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0], "a");
  m.default_entry_names = {kOctomapName};
  m.default_entry_values = {true};
  EXPECT_EQ(allowedAgainst(m, kOctomapName).size(), 2u);
  clearAllowed(m, kOctomapName);
  EXPECT_TRUE(allowedAgainst(m, kOctomapName).empty());
}

TEST(Acm, SplitLinks)
{
  auto v = splitLinks("right_blade_link;left_blade_link, wrist_link");
  ASSERT_EQ(v.size(), 3u);
  EXPECT_EQ(v[2], "wrist_link");
  EXPECT_TRUE(splitLinks("").empty());
}

// ------------------------------------------------------------------------------------------------ L3
TEST(Operator, StartRowPromptNamesTheBlindSweep)
{
  auto low = [](std::string x) {for (auto & c : x) {c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));} return x;};
  const auto t = low(ackPrompt("start_row", true));
  EXPECT_NE(t.find("blind"), std::string::npos) << t;
  EXPECT_NE(t.find("sweep"), std::string::npos) << t;
  const auto u = low(ackPrompt("start_row", false));
  EXPECT_EQ(u.find("blind"), std::string::npos);
  EXPECT_EQ(ackPrompt("clear_to_drive", true).find("blind"), std::string::npos);
}

// ------------------------------------------------------------------------------------------------ L4
TEST(CutPlan, PreCutIsStandoffBehindTheCutPoint)
{
  CutPlan p;
  p.cut_point.header.frame_id = "base_footprint";
  p.cut_point.pose.position.x = 0.5;
  p.cut_point.pose.position.y = 0.3;
  p.cut_point.pose.position.z = 0.4;
  p.cut_point.pose.orientation.w = 1.0;
  auto q = preCutPoint(p, 0.030);
  EXPECT_NEAR(q.point.x, 0.5, 1e-9);
  EXPECT_NEAR(q.point.z, 0.4 - 0.030, 1e-9);            // identity: approach = +z
  // rotate 90 deg about y: z axis -> +x
  p.cut_point.pose.orientation.w = std::sqrt(0.5);
  p.cut_point.pose.orientation.y = std::sqrt(0.5);
  q = preCutPoint(p, 0.030);
  EXPECT_NEAR(q.point.x, 0.5 - 0.030, 1e-9);
  EXPECT_NEAR(q.point.z, 0.4, 1e-9);
  EXPECT_EQ(q.header.frame_id, "base_footprint");
}

// ------------------------------------------------------------------------------------------------ L5
TEST(Params, BandCount)
{
  BtParams p;
  EXPECT_EQ(p.band_height_m, 0.05);                      // student decision 7
  EXPECT_EQ(p.cut_timeout_ms, 60000);                    // student 2026-12-22 (was 15000, decision 10)
  EXPECT_TRUE(p.ack_before_drive);                       // decision 9
  EXPECT_FALSE(p.spray_enabled);                         // Q1
  EXPECT_EQ(levelCount(p), 4);
  p.band_height_m = 0.15;
  EXPECT_EQ(levelCount(p), 2);
}

// ------------------------------------------------------------------------------------------------ L6
TEST(FaultLatch, KeepsFirstReason)
{
  FaultLatch l;
  EXPECT_FALSE(l.isSet());
  l.raise("first");
  l.raise("second");
  EXPECT_TRUE(l.isSet());
  EXPECT_EQ(l.reason(), "first");
  EXPECT_EQ(l.raiseCount(), 2);
  l.clear();
  EXPECT_FALSE(l.isSet());
  EXPECT_TRUE(l.reason().empty());
}

TEST(Safety, HardwareOkIgnoresPositionValidityAndHoming)
{
  greenhouse_interfaces::msg::SafetyStatus s;
  s.link_ok = true; s.enabled = true; s.controllers_ok = true; s.clock_ok = true;
  s.position_valid_arm = false; s.homing = true;          // board D3: healthy=false then, but the guard must stay green
  std::string why;
  EXPECT_TRUE(BtContext::hardwareOk(s, why)) << why;
  s.estop = true;
  EXPECT_FALSE(BtContext::hardwareOk(s, why));
  s.estop = false; s.fault = true;
  EXPECT_FALSE(BtContext::hardwareOk(s, why));
  s.fault = false; s.link_ok = false;
  EXPECT_FALSE(BtContext::hardwareOk(s, why));
}
