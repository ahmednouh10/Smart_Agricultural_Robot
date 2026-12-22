// PHASE2_TESTS_B.md T1..T6: the real main_tree.xml against the real node classes and mocked servers.
#include <gtest/gtest.h>
#include <tinyxml2.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>

#include "behaviortree_cpp/xml_parsing.h"
#include "greenhouse_bt/executor_setup.hpp"
#include "mock_world.hpp"

using namespace gbt_test;
using greenhouse_bt::allowedAgainst;
using greenhouse_bt::ArmState;
using greenhouse_bt::kOctomapName;

namespace
{
const std::string kMain = std::string(TREE_DIR) + "/main_tree.xml";
const std::string kModel = std::string(TREE_DIR) + "/nodes_model.xml";

std::string normType(std::string t)
{
  const std::string ns = "greenhouse_bt::";
  auto p = t.find(ns);
  if (p != std::string::npos) {t.erase(p, ns.size());}
  return t;
}

// (tag + ID) -> set of "direction:name:type"
std::map<std::string, std::set<std::string>> readModel(const std::string & xml_text)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(xml_text.c_str()) != tinyxml2::XML_SUCCESS) {throw std::runtime_error("model xml does not parse");}
  std::map<std::string, std::set<std::string>> out;
  auto * root = doc.FirstChildElement("root");
  auto * tm = root ? root->FirstChildElement("TreeNodesModel") : nullptr;
  if (!tm) {throw std::runtime_error("no TreeNodesModel");}
  for (auto * e = tm->FirstChildElement(); e; e = e->NextSiblingElement()) {
    const std::string tag = e->Name();
    if (tag == "SubTree") {continue;}
    std::set<std::string> ports;
    for (auto * p = e->FirstChildElement(); p; p = p->NextSiblingElement()) {
      ports.insert(std::string(p->Name()) + ":" + p->Attribute("name") + ":" + normType(p->Attribute("type") ? p->Attribute("type") : ""));
    }
    out[tag + " " + e->Attribute("ID")] = ports;
  }
  return out;
}

std::vector<std::string> diff(const std::map<std::string, std::set<std::string>> & a, const std::map<std::string, std::set<std::string>> & b)
{
  std::vector<std::string> d;
  for (const auto & kv : a) {
    auto it = b.find(kv.first);
    if (it == b.end()) {d.push_back("only in generated: " + kv.first); continue;}
    if (kv.second != it->second) {d.push_back("ports differ: " + kv.first);}
  }
  for (const auto & kv : b) {if (!a.count(kv.first)) {d.push_back("only in file: " + kv.first);}}
  return d;
}

std::string slurp(const std::string & path)
{
  std::ifstream f(path);
  return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

greenhouse_bt::BtParams twoBands()
{
  greenhouse_bt::BtParams p;
  p.z_max = 0.25;   // bands at lift 0.20 and 0.25
  return p;
}

greenhouse_bt::ExecutorParams execParams(const greenhouse_bt::BtParams & p)
{
  greenhouse_bt::ExecutorParams e;
  e.bt = p;
  e.n_stations = 1;
  return e;
}

int idx(const std::vector<greenhouse_bt::Event> & ev, const std::string & name, int from = 0)
{
  for (int i = from; i < static_cast<int>(ev.size()); ++i) {if (ev[i].name == name) {return i;}}
  return -1;
}
int cnt(const std::vector<greenhouse_bt::Event> & ev, const std::string & name)
{
  int n = 0;
  for (const auto & e : ev) {if (e.name == name) {++n;}}
  return n;
}
}  // namespace

// ----------------------------------------------------------------------------------------------------------------------- T1
TEST(Tree, MainTreeLoadsWithEveryNodeRegistered)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  fx.factory.registerBehaviorTreeFromFile(kMain);
  BT::Tree t;
  EXPECT_NO_THROW(t = fx.factory.createTree("Brain"));
  EXPECT_NO_THROW(greenhouse_bt::setGlobals(t.rootBlackboard(), execParams(greenhouse_bt::BtParams())));
  EXPECT_EQ(t.rootBlackboard()->get<int>("n_levels"), 4);          // 5 cm bands over 0.20..0.35
  EXPECT_EQ(t.rootBlackboard()->get<unsigned int>("cut_timeout_ms"), 60000u);
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("ack_before_drive"));
  EXPECT_FALSE(t.rootBlackboard()->get<bool>("spray_enabled"));
}

// ----------------------------------------------------------------------------------------------------------------------- T2
TEST(Tree, GeneratedNodeModelEqualsTheHandWrittenOne)
{
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  const auto generated = readModel(BT::writeTreeNodesModelXML(fx.factory));
  const auto file_text = slurp(kModel);
  const auto file = readModel(file_text);
  const auto d = diff(generated, file);
  for (const auto & x : d) {ADD_FAILURE() << x;}
  EXPECT_TRUE(d.empty());
  EXPECT_GE(generated.size(), 40u);
  // PC2: a perturbed copy must be detected
  std::string bad = file_text;
  const auto p = bad.find("type=\"int\"");
  ASSERT_NE(p, std::string::npos);
  bad.replace(p, 10, "type=\"double\"");
  EXPECT_FALSE(diff(generated, readModel(bad)).empty());
}

// ----------------------------------------------------------------------------------------------------------------------- T3
TEST(Tree, XmllintValidatesWithTheGeneratedXsd)
{
  if (std::system("which xmllint > /dev/null 2>&1") != 0) {GTEST_SKIP() << "xmllint not installed";}
  Fixture fx;
  ASSERT_TRUE(fx.ready);
  const std::string xsd = "/tmp/greenhouse_bt_test_" + std::to_string(::getpid()) + ".xsd";
  {std::ofstream(xsd) << BT::writeTreeXSD(fx.factory);}
  const std::string cmd = "xmllint --noout --schema " + xsd + " " + kMain + " > /tmp/greenhouse_bt_xmllint.txt 2>&1";
  const int rc = std::system(cmd.c_str());
  EXPECT_EQ(rc, 0) << slurp("/tmp/greenhouse_bt_xmllint.txt");
  std::remove(xsd.c_str());
}

// ----------------------------------------------------------------------------------------------------------------------- T4
namespace
{
// ticks `Mission` at 10 ms; sends the operator's ack when the start_row prompt shows
BT::NodeStatus runMission(Fixture & fx, BT::Tree & t, double timeout_s)
{
  bool acked = false;
  const auto t0 = Clock::now();
  while (std::chrono::duration<double>(Clock::now() - t0).count() < timeout_s) {
    const auto s = t.tickOnce();
    if (s != BT::NodeStatus::RUNNING) {return s;}
    if (!acked) {
      for (const auto & x : fx.world->statusTexts()) {if (x.find("START ROW") != std::string::npos) {fx.world->say("ack"); acked = true; break;}}
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return BT::NodeStatus::RUNNING;
}
}  // namespace

TEST(Tree, HappyPathOnMocks)
{
  Fixture fx(twoBands());
  ASSERT_TRUE(fx.ready);
  const auto original = fx.world->acmCopy();
  fx.world->leaves_left = 2;
  fx.factory.registerBehaviorTreeFromFile(kMain);
  auto t = fx.factory.createTree("Mission");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams(twoBands()));
  EXPECT_EQ(runMission(fx, t, 90.0), BT::NodeStatus::SUCCESS);
  const auto ev = fx.ctx->events();
  EXPECT_EQ(cnt(ev, "look_arrived"), 2);
  EXPECT_EQ(cnt(ev, "jaws_through"), 2);
  EXPECT_EQ(cnt(ev, "acm_relaxed"), 2);
  EXPECT_EQ(cnt(ev, "acm_restored"), 2);
  EXPECT_EQ(cnt(ev, "verify_end"), 2);
  EXPECT_EQ(cnt(ev, "StationReady"), 2);                  // one per side
  // order inside the first leaf
  const int a = idx(ev, "look_arrived"), b = idx(ev, "look_done"), c = idx(ev, "align_start"), d = idx(ev, "acm_relaxed"),
    e = idx(ev, "jaws_through"), f = idx(ev, "acm_restored"), g = idx(ev, "verify_start"), h = idx(ev, "verify_end");
  EXPECT_TRUE(a < b && b < c && c < d && d < e && e < f && f < g && g < h) << a << b << c << d << e << f << g << h;
  // every MoveArm goal was preceded by its own pause_servo (alternating P G P G ...)
  std::string last;
  int goals = 0;
  for (const auto & x : fx.world->eventsCopy()) {
    if (x.second == "/servo_node/pause_servo:call") {EXPECT_NE(last, "P"); last = "P";}
    if (x.second == "/arm_commander/move_arm:goal") {EXPECT_EQ(last, "P"); last = "G"; ++goals;}
  }
  std::cout << "[ INFO ] MoveArm goals in the happy path: " << goals << "\n";
  EXPECT_GE(goals, 2 * 6);   // >= 6 distinct moves per leaf (look, pre-cut, approach, retract, retract-to-safe, stow) for 2 leaves
  EXPECT_EQ(fx.world->align->n_goals.load(), 2);
  EXPECT_TRUE(waitFor([&]() {return allowedAgainst(fx.world->acmCopy(), kOctomapName).empty();}, 1.0));
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
  EXPECT_FALSE(fx.ctx->latch.isSet());
  EXPECT_EQ(fx.ctx->arm.state(), ArmState::Idle);
  EXPECT_EQ(fx.world->count("blacklist:leaf0"), 0);
  // student decision 2026-12-06: every side scans its bands top -> bottom (first band = n_levels - 1, never goes back up)
  {
    std::lock_guard<std::mutex> lk(fx.world->inspect->m);
    const auto & ig = fx.world->inspect->goals;
    ASSERT_FALSE(ig.empty());
    std::vector<std::string> sides;
    for (size_t i = 0; i < ig.size(); ++i) {
      if (i == 0 || ig[i].side != ig[i - 1].side) {
        sides.push_back(ig[i].side);
        EXPECT_EQ(ig[i].z_level, 1) << "side " << ig[i].side << " must start at the top band";
      } else {
        EXPECT_LE(ig[i].z_level, ig[i - 1].z_level) << "band order went up at inspect goal " << i;
      }
    }
    EXPECT_EQ(sides.size(), 2u);                                   // LEFT then RIGHT, each scanned once
    EXPECT_EQ(ig.back().z_level, 0);                                // ends at the lowest band
  }
  (void)original;
}

// ----------------------------------------------------------------------------------------------------------------------- T5
TEST(Tree, UnhealthyDuringTheCutEndsInSafeStop)
{
  Fixture fx(twoBands());
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 1;
  fx.factory.registerBehaviorTreeFromFile(kMain);
  auto t = fx.factory.createTree("Brain");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams(twoBands()));
  bool acked = false;
  ASSERT_TRUE(fx.tickUntil(t, [&]() {
      if (!acked) {for (const auto & x : fx.world->statusTexts()) {if (x.find("START ROW") != std::string::npos) {fx.world->say("ack"); acked = true; break;}}}
      // the shear opens before the approach (since 2026-12-22 the approach waits for it), then its closing never ends: ActuateShear stays RUNNING
      if (idx(fx.ctx->events(), "align_start") >= 0 && fx.world->gripper->n_done.load() >= 1) {fx.world->gripper->mode = Mode::HOLD;}
      // wait for the CUT itself: the first gripper goal is the shear-open command before the approach (reviewer fix 2026-12-05)
      return idx(fx.ctx->events(), "shear_close_cmd") >= 0 && fx.world->gripper->n_goals.load() >= 2;
    }, 60.0));
  const int goals_before = fx.world->move_arm->n_goals.load();
  auto s = fx.world->safetyOk();
  s.estop = true; s.healthy = false;
  fx.world->setSafety(s);
  ASSERT_TRUE(fx.tickUntil(t, [&]() {return fx.ctx->arm.state() == ArmState::Halted;}, 3.0));
  EXPECT_TRUE(fx.tickUntil(t, [&]() {return idx(fx.ctx->events(), "arm_halted") >= 0 && idx(fx.ctx->events(), "fault_notified") >= 0;}, 4.0));
  EXPECT_TRUE(waitFor([&]() {return fx.world->gripper->n_cancels.load() >= 1;}, 2.0));   // the running ActuateShear was halted and cancelled its goal
  EXPECT_TRUE(waitFor([&]() {return allowedAgainst(fx.world->acmCopy(), kOctomapName).empty();}, 2.0));   // the decorator restored on halt
  EXPECT_TRUE(t.rootBlackboard()->get<bool>("needs_homing"));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  fx.tickUntil(t, []() {return false;}, 0.5);
  EXPECT_EQ(fx.world->move_arm->n_goals.load(), goals_before);      // no arm goal after the halt
  EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
}

// ---------------------------------------------------------------------------------- camera check before each drive (student 2026-12-18)
namespace
{
// one Brain run over 2 stations without leaves, the operator acknowledges everything; ends at the drive goal, at a notified fault or after `s`
void driveOrFault(Fixture & fx, BT::Tree & t, double s)
{
  size_t seen = 0;
  fx.tickUntil(t, [&]() {
      const auto txt = fx.world->statusTexts();
      for (; seen < txt.size(); ++seen) {
        if (txt[seen].find("START ROW") != std::string::npos || txt[seen].find("CLEAR TO DRIVE") != std::string::npos) {fx.world->say("ack");}
      }
      return fx.world->drive->n_goals.load() > 0 || idx(fx.ctx->events(), "fault_notified") >= 0;
    }, s);
}
}  // namespace

TEST(Tree, CameraCheckBeforeTheDrive)
{
  auto par = twoBands(); par.server_wait_ms = 600;
  for (const std::string how : {"alive", "camera silent", "program dead"}) {
    SCOPED_TRACE(how);
    Fixture fx(par);
    ASSERT_TRUE(fx.ready);
    fx.world->leaves_left = 0;
    if (how == "camera silent") {
      fx.world->perception_ready->handler = [](const std_srvs::srv::Trigger::Request &, std_srvs::srv::Trigger::Response & r) {r.success = false; r.message = "no picture";};
    }
    if (how == "program dead") {fx.world->perception_ready->disable();}
    fx.factory.registerBehaviorTreeFromFile(kMain);
    auto t = fx.factory.createTree("Brain");
    auto e = execParams(par); e.n_stations = 2;
    greenhouse_bt::setGlobals(t.rootBlackboard(), e);
    driveOrFault(fx, t, 60.0);
    const auto ev = fx.ctx->events();
    if (how == "alive") {
      EXPECT_EQ(fx.world->drive->n_goals.load(), 1);
      EXPECT_EQ(fx.world->perception_ready->calls.load(), 1);
      EXPECT_GE(idx(ev, "perception_ready"), 0);
      EXPECT_LT(idx(ev, "fault_notified"), 0);
    } else {
      EXPECT_EQ(fx.world->drive->n_goals.load(), 0);              // the wheels never get a goal
      const int f = idx(ev, "fault_notified");
      ASSERT_GE(f, 0);
      EXPECT_NE(ev[f].detail.find("PerceptionReady"), std::string::npos) << ev[f].detail;   // the operator is told why
    }
    EXPECT_EQ(fx.ctx->halt_violations.load(), 0);
  }
}

// ------------------------------------------------------------------------------------------------------------ review 2026-12-22 (N5, N7, battery)
TEST(Tree, StationCounterStartsAgainAfterTheRow)
{
  Fixture fx(twoBands());
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 0;
  fx.factory.registerBehaviorTreeFromFile(kMain);
  auto t = fx.factory.createTree("Mission");
  auto e = execParams(twoBands()); e.n_stations = 3;
  greenhouse_bt::setGlobals(t.rootBlackboard(), e);
  t.rootBlackboard()->set<int>("station_index", 2);                       // the last station of the row
  EXPECT_EQ(runMission(fx, t, 60.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(t.rootBlackboard()->get<int>("station_index"), 0) << "the next row would end after one station";
}

TEST(Tree, FailedInspectionAfterAGoodCutDoesNotBlacklistTheLeaf)
{
  Fixture fx(twoBands());
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 1;
  fx.factory.registerBehaviorTreeFromFile(kMain);
  auto t = fx.factory.createTree("Mission");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams(twoBands()));
  std::atomic<bool> stop{false}; std::atomic<int> failed{0};
  std::thread w([&]() {                                                   // only the inspection that follows the cut fails
      if (!waitFor([&]() {return stop || idx(fx.ctx->events(), "verify_end") >= 0;}, 60.0) || stop) {return;}
      const int n = fx.world->inspect->n_done.load(); fx.world->inspect->mode = Mode::ABORT;
      waitFor([&]() {return stop || fx.world->inspect->n_done.load() > n;}, 20.0); fx.world->inspect->mode = Mode::SUCCEED; failed = 1;
    });
  EXPECT_EQ(runMission(fx, t, 60.0), BT::NodeStatus::SUCCESS);
  stop = true; w.join();
  EXPECT_EQ(failed.load(), 1); EXPECT_EQ(cnt(fx.ctx->events(), "jaws_through"), 1);
  EXPECT_EQ(fx.world->count("blacklist:leaf0"), 0) << "the leaf was cut and seen to be gone";
}

// Amendment 30: nothing was between the jaws, so the leaf hangs: back out straight, no look, the leaf goes to the retry list
TEST(Tree, AnEmptyCloseIsNotACut)
{
  Fixture fx(twoBands());
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 1;
  fx.ctx->p.shear_empty_close_s = 0.5;                                     // the mock shear closes in a few ms
  fx.factory.registerBehaviorTreeFromFile(kMain);
  auto t = fx.factory.createTree("Mission");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams(twoBands()));
  EXPECT_EQ(runMission(fx, t, 60.0), BT::NodeStatus::SUCCESS);
  const auto ev = fx.ctx->events();
  EXPECT_EQ(cnt(ev, "jaws_through"), 1); EXPECT_EQ(cnt(ev, "verify_start"), 0);
  EXPECT_EQ(fx.world->count("blacklist:leaf0"), 1);
  const int c = idx(ev, "jaws_through"), r = idx(ev, "acm_restored"), b = idx(ev, "blacklist");
  EXPECT_TRUE(c >= 0 && c < r && r < b) << "the straight retract comes first";
  EXPECT_FALSE(fx.ctx->latch.isSet());
}

TEST(Tree, LowBatteryStopsBetweenTwoLeavesNotInACut)
{
  auto p = twoBands(); p.battery_min_v = 11.0; p.battery_low_s = 0.2;
  Fixture fx(p);
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 2;
  fx.factory.registerBehaviorTreeFromFile(kMain);
  auto t = fx.factory.createTree("Brain");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams(p));
  bool acked = false, low = false;
  EXPECT_TRUE(fx.tickUntil(t, [&]() {
      if (!acked) {for (const auto & x : fx.world->statusTexts()) {if (x.find("START ROW") != std::string::npos) {fx.world->say("ack"); acked = true; break;}}}
      if (!low && idx(fx.ctx->events(), "align_start") >= 0) {auto s = fx.world->safetyOk(); s.battery_v = 10.0f; fx.world->setSafety(s); low = true;}
      return idx(fx.ctx->events(), "fault_notified") >= 0;
    }, 60.0));
  const auto ev = fx.ctx->events();
  EXPECT_EQ(cnt(ev, "jaws_through"), 1); EXPECT_EQ(cnt(ev, "verify_end"), 1) << "the running cut is finished, the next leaf is not started";
  const int f = idx(ev, "fault_notified"); ASSERT_GE(f, 0); EXPECT_NE(ev[f].detail.find("battery"), std::string::npos) << ev[f].detail;
}

// ----------------------------------------------------------------------------------------------------------------------- T6
TEST(Tree, FailedConfirmationRetractsBlacklistsAndMissionContinues)
{
  Fixture fx(twoBands());
  ASSERT_TRUE(fx.ready);
  fx.world->leaves_left = 1;
  fx.world->n_refine_ok = 0;                              // closeup and backup view both fail
  fx.factory.registerBehaviorTreeFromFile(kMain);
  auto t = fx.factory.createTree("Mission");
  greenhouse_bt::setGlobals(t.rootBlackboard(), execParams(twoBands()));
  EXPECT_EQ(runMission(fx, t, 90.0), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(fx.world->count("blacklist:leaf0"), 1);
  EXPECT_EQ(fx.world->count("/perception/get_look_pose:call"), 2);   // primary + backup view
  const auto ev = fx.ctx->events();
  EXPECT_LT(idx(ev, "node_failure"), idx(ev, "blacklist"));
  EXPECT_EQ(cnt(ev, "jaws_through"), 0);
  EXPECT_EQ(cnt(ev, "acm_relaxed"), 0);
  EXPECT_FALSE(fx.ctx->latch.isSet());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
