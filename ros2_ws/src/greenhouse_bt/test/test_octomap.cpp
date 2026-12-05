// PHASE2_TESTS_B.md O1..O10: ScopedAllowOctomap and VerifyAcmClosed against a mocked planning scene (whole-matrix replace semantics).
#include <gtest/gtest.h>

#include <algorithm>

#include "behaviortree_cpp/action_node.h"
#include "mock_world.hpp"

using namespace gbt_test;
using greenhouse_bt::allowedAgainst;
using greenhouse_bt::kOctomapName;
using greenhouse_bt::sameMatrix;
using Acm = moveit_msgs::msg::AllowedCollisionMatrix;

namespace
{
// the child of the decorator: records what the planning scene looked like while it ran
class AcmProbe : public BT::StatefulActionNode
{
public:
  AcmProbe(const std::string & n, const BT::NodeConfig & c, MockWorld * w) : BT::StatefulActionNode(n, c), w_(w) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("mode", "success", "success | failure | run")};}
  BT::NodeStatus onStart() override {++starts; return step();}
  BT::NodeStatus onRunning() override {return step();}
  void onHalted() override {++halts;}
  static inline std::atomic<int> starts{0}, halts{0};
  static inline std::mutex m;
  static inline Acm seen;
private:
  BT::NodeStatus step()
  {
    {
      std::lock_guard<std::mutex> lk(m);
      seen = w_->acmCopy();
    }
    std::string mode = "success";
    getInput("mode", mode);
    if (mode == "run") {return BT::NodeStatus::RUNNING;}
    return mode == "success" ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
  MockWorld * w_;
};

Acm originalAcm(MockWorld & w) {return w.acmCopy();}

Acm strip(Acm a)   // remove the <octomap> name (row and column) to compare "everything else"
{
  auto it = std::find(a.entry_names.begin(), a.entry_names.end(), kOctomapName);
  if (it == a.entry_names.end()) {return a;}
  const std::size_t i = static_cast<std::size_t>(it - a.entry_names.begin());
  a.entry_names.erase(it);
  a.entry_values.erase(a.entry_values.begin() + static_cast<long>(i));
  for (auto & r : a.entry_values) {r.enabled.erase(r.enabled.begin() + static_cast<long>(i));}
  return a;
}

std::vector<std::string> sorted(std::vector<std::string> v) {std::sort(v.begin(), v.end()); return v;}

struct F : Fixture
{
  explicit F(greenhouse_bt::BtParams p = greenhouse_bt::BtParams()) : Fixture(p)
  {
    factory.registerNodeType<AcmProbe>("AcmProbe", world.get());
    AcmProbe::starts = 0;
    AcmProbe::halts = 0;
    original = originalAcm(*world);
  }
  Acm original;
};
}  // namespace

TEST(ScopedAllowOctomap, RelaxesOnlyTheBladesAndRestoresOnSuccess)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<ScopedAllowOctomap timeout_s=\"2.0\"><AcmProbe mode=\"success\"/></ScopedAllowOctomap>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  {
    std::lock_guard<std::mutex> lk(AcmProbe::m);
    EXPECT_EQ(sorted(allowedAgainst(AcmProbe::seen, kOctomapName)), std::vector<std::string>({"left_blade_link", "right_blade_link"}));
    EXPECT_TRUE(sameMatrix(strip(AcmProbe::seen), fx.original));   // every other entry equals the original
  }
  EXPECT_TRUE(sameMatrix(fx.world->acmCopy(), fx.original) || (allowedAgainst(fx.world->acmCopy(), kOctomapName).empty() &&
    sameMatrix(strip(fx.world->acmCopy()), fx.original)));
  EXPECT_TRUE(allowedAgainst(fx.world->acmCopy(), kOctomapName).empty());
  EXPECT_EQ(fx.world->n_applies.load(), 2);
  ASSERT_EQ(fx.world->applied.size(), 2u);
  EXPECT_TRUE(fx.world->apply_is_diff[0]);
  EXPECT_FALSE(fx.world->applied[0].entry_names.empty());          // the whole matrix, not a partial entry
  EXPECT_TRUE(sameMatrix(fx.world->applied[1], fx.original));      // the restore IS the saved original
  EXPECT_FALSE(fx.ctx->latch.isSet());
}

TEST(ScopedAllowOctomap, RestoresWhenTheChildFails)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<ScopedAllowOctomap><AcmProbe mode=\"failure\"/></ScopedAllowOctomap>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(sameMatrix(fx.world->applied.back(), fx.original));
  EXPECT_TRUE(allowedAgainst(fx.world->acmCopy(), kOctomapName).empty());
  EXPECT_FALSE(fx.ctx->latch.isSet());
}

TEST(ScopedAllowOctomap, RestoresWhenHaltedByTheTimeoutTimerThread)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<Timeout msec=\"400\"><ScopedAllowOctomap><AcmProbe mode=\"run\"/></ScopedAllowOctomap></Timeout>");
  EXPECT_EQ(fx.run(t, 5.0), BT::NodeStatus::FAILURE);
  EXPECT_GE(AcmProbe::halts.load(), 1);
  ASSERT_TRUE(waitFor([&]() {return fx.world->n_applies.load() == 2 && allowedAgainst(fx.world->acmCopy(), kOctomapName).empty();}, 1.5));
  EXPECT_TRUE(sameMatrix(fx.world->applied.back(), fx.original));
  EXPECT_FALSE(fx.ctx->latch.isSet());
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

TEST(ScopedAllowOctomap, RestoresWhenHaltedByReactiveSequence)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<ReactiveSequence><SystemHealthy/><ScopedAllowOctomap><AcmProbe mode=\"run\"/></ScopedAllowOctomap></ReactiveSequence>");
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return !allowedAgainst(fx.world->acmCopy(), kOctomapName).empty();}, 3.0));
  auto s = fx.world->safetyOk();
  s.estop = true;
  fx.world->setSafety(s);
  EXPECT_TRUE(fx.tickUntil(t, [&]() {return t.rootNode()->status() == BT::NodeStatus::FAILURE || t.rootNode()->status() == BT::NodeStatus::IDLE;}, 2.0));
  ASSERT_TRUE(waitFor([&]() {return allowedAgainst(fx.world->acmCopy(), kOctomapName).empty();}, 1.5));
  EXPECT_TRUE(sameMatrix(fx.world->applied.back(), fx.original));
}

TEST(ScopedAllowOctomap, RefusedRelaxMeansNothingRelaxedAndChildNeverRuns)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  fx.world->apply_refuse = true;
  auto t = fx.make("<ScopedAllowOctomap><AcmProbe mode=\"success\"/></ScopedAllowOctomap>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_EQ(AcmProbe::starts.load(), 0);
  EXPECT_TRUE(sameMatrix(fx.world->acmCopy(), fx.original));
}

TEST(ScopedAllowOctomap, PositiveControlRefusedRestoreRaisesTheLatch)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  fx.world->apply_refuse_from = 1;   // the 2nd apply (the restore) is refused
  auto t = fx.make("<ScopedAllowOctomap><AcmProbe mode=\"success\"/></ScopedAllowOctomap>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(fx.ctx->latch.isSet());
  EXPECT_NE(fx.ctx->latch.reason().find("restore"), std::string::npos);
}

TEST(ScopedAllowOctomap, HaltWhileTheRelaxIsInFlightEndsRestored)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  fx.world->apply_scene->delay_ms = 300;
  auto t = fx.make("<ScopedAllowOctomap timeout_s=\"2.0\"><AcmProbe mode=\"run\"/></ScopedAllowOctomap>");
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.world->count("/get_planning_scene:call") == 1;}, 3.0));
  for (int i = 0; i < 5; ++i) {t.tickOnce(); std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  t.haltTree();                                    // the apply is still being processed by the (slow) server
  EXPECT_EQ(AcmProbe::starts.load(), 0);
  ASSERT_TRUE(waitFor([&]() {return fx.world->n_applies.load() == 2;}, 3.0));
  ASSERT_TRUE(waitFor([&]() {return allowedAgainst(fx.world->acmCopy(), kOctomapName).empty();}, 1.0));
  EXPECT_TRUE(sameMatrix(fx.world->applied.back(), fx.original));   // the restore came AFTER the relax: final state closed
  EXPECT_FALSE(fx.ctx->latch.isSet());
}

TEST(ScopedAllowOctomap, HaltWhenIdleSendsNothing)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<ScopedAllowOctomap><AcmProbe mode=\"run\"/></ScopedAllowOctomap>");
  t.haltTree();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(fx.world->n_applies.load(), 0);
  EXPECT_EQ(fx.world->count("/get_planning_scene:call"), 0);
}

TEST(VerifyAcmClosed, ReappliesAClosedMatrixAndReportsTheFault)
{
  F fx;
  ASSERT_TRUE(fx.ready);
  // clean: nothing to do
  auto t0 = fx.make("<VerifyAcmClosed timeout_s=\"2.0\"/>");
  EXPECT_EQ(fx.run(t0, 3.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(fx.world->n_applies.load(), 0);
  // an <octomap> entry left open
  Acm open = fx.original;
  greenhouse_bt::setAllowed(open, kOctomapName, {"right_blade_link"}, true);
  fx.world->setAcm(open);
  auto t1 = fx.make("<VerifyAcmClosed timeout_s=\"2.0\"/>");
  EXPECT_EQ(fx.run(t1, 3.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(fx.world->n_applies.load(), 1);
  EXPECT_TRUE(allowedAgainst(fx.world->acmCopy(), kOctomapName).empty());
  bool fault_text = false;
  for (const auto & s : fx.world->statusTexts()) {if (s.find("octomap") != std::string::npos && s.find("FAULT") != std::string::npos) {fault_text = true;}}
  EXPECT_TRUE(fault_text);
  bool ev = false;
  for (const auto & e : fx.ctx->events()) {if (e.name == "acm_fault") {ev = true;}}
  EXPECT_TRUE(ev);
}

TEST(ScopedAllowOctomap, LinkListComesFromTheParameter)
{
  greenhouse_bt::BtParams p;
  p.octomap_links = {"wrist_link", "base_link"};
  F fx(p);
  ASSERT_TRUE(fx.ready);
  auto t = fx.make("<ScopedAllowOctomap><AcmProbe mode=\"success\"/></ScopedAllowOctomap>");
  EXPECT_EQ(fx.run(t, 4.0), BT::NodeStatus::SUCCESS);
  std::lock_guard<std::mutex> lk(AcmProbe::m);
  EXPECT_EQ(sorted(allowedAgainst(AcmProbe::seen, kOctomapName)), std::vector<std::string>({"base_link", "wrist_link"}));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
