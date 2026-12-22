// The SystemInterface end to end against the in-process fake ESP32 (real clock): HELLO/config check, activation
// without a jump, arm tracking with the lead delay, steering through the linkage table, drive integration, GPIO.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <map>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "greenhouse_robot_hardware/greenhouse_robot_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp_lifecycle/state.hpp"

constexpr uint8_t kArmBoard = gh_hw::kAxisBoard[gh_hw::LIFT], kSensorBoard = gh_hw::kAxisBoard[gh_hw::DRIVE];   // equal with one board
namespace hi = hardware_interface;
using greenhouse_robot_hardware::GreenhouseRobotSystem;

namespace
{
hi::ComponentInfo joint(const std::string & n, std::vector<std::string> cmds, std::map<std::string, std::string> params = {})
{
  hi::ComponentInfo c; c.name = n; c.type = "joint"; c.parameters.insert(params.begin(), params.end());
  for (auto & x : cmds) {hi::InterfaceInfo i; i.name = x; c.command_interfaces.push_back(i);}
  for (const char * s : {"position", "velocity"}) {hi::InterfaceInfo i; i.name = s; c.state_interfaces.push_back(i);}
  return c;
}
hi::HardwareInfo robot_info()
{
  hi::HardwareInfo h; h.name = "GreenhouseRobotSystem"; h.type = "system";
  h.hardware_class_type = "greenhouse_robot_hardware/GreenhouseRobotSystem";
  h.hardware_parameters = {{"transport", "fake"}};
  h.joints = {joint("rear_right_wheel_joint", {"velocity"}), joint("rear_left_wheel_joint", {"velocity"}),
    joint("front_right_steering_joint", {"position"}), joint("front_left_steering_joint", {"position"}),
    joint("front_right_wheel_joint", {}), joint("front_left_wheel_joint", {}),
    joint("lift_joint", {"position", "velocity"}), joint("shoulder_joint", {"position", "velocity"}),
    joint("elbow_joint", {"position", "velocity"}), joint("wrist_pitch_joint", {"position"}), joint("right_blade_joint", {"position"}),
    joint("left_blade_joint", {}, {{"mimic", "right_blade_joint"}, {"multiplier", "1.0"}})};
  hi::ComponentInfo g; g.name = "esp32"; g.type = "gpio";
  for (const char * s : {"link_ok", "enabled", "position_valid_arm", "fault", "clamp_count", "clamp_axes", "clock_offset_us", "link_delay_us", "queue_depth", "watchdog"}) {hi::InterfaceInfo i; i.name = s; g.state_interfaces.push_back(i);}
  hi::InterfaceInfo m; m.name = "mode_request"; g.command_interfaces.push_back(m);
  h.gpios = {g};
  return h;
}
}  // namespace

TEST(GreenhouseRobotSystem, FakeEsp32EndToEnd)
{
  GreenhouseRobotSystem sys; rclcpp_lifecycle::State st;
  ASSERT_EQ(sys.on_init(robot_info()), hi::CallbackReturn::SUCCESS);
  auto states = sys.export_state_interfaces(); auto cmds = sys.export_command_interfaces();
  auto S = [&](const std::string & n) {for (auto & s : states) {if (s.get_name() == n) {return s.get_value();}} ADD_FAILURE() << n; return 0.0;};
  auto C = [&](const std::string & n, double v) {for (auto & c : cmds) {if (c.get_name() == n) {c.set_value(v); return;}} ADD_FAILURE() << n;};
  ASSERT_EQ(sys.on_configure(st), hi::CallbackReturn::SUCCESS);
  ASSERT_EQ(sys.on_activate(st), hi::CallbackReturn::SUCCESS);

  const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.01); const rclcpp::Time t0(0, 0, RCL_STEADY_TIME);
  auto cycle = [&]() {ASSERT_EQ(sys.read(t0, dt), hi::return_type::OK); ASSERT_EQ(sys.write(t0, dt), hi::return_type::OK);
                      std::this_thread::sleep_for(std::chrono::milliseconds(10));};
  for (int k = 0; k < 20; ++k) {cycle();}
  EXPECT_EQ(S("esp32/enabled"), 1.0);
  EXPECT_EQ(S("esp32/link_ok"), 1.0);
  EXPECT_NEAR(S("shoulder_joint/position"), 0.0, 1e-3) << "no jump on activation";

  const double d10 = 10.0 * M_PI / 180.0;
  // kingpin pair whose single-track (Ackermann centre) angle is 10 deg: use the CAD table at the same nut position
  const double s10 = gh_hw::nut_from_single_track(d10);
  const double dl = gh_hw::left_from_nut(s10), dr = gh_hw::right_from_nut(s10);
  // every reference stays inside its planning limits (shoulder 0 -> 0.3 rad, wheels 1 rad/s^2, single-track angle
  // 0 -> 10 deg over 3 s), so the firmware clamp must never act. Steps (as ackermann_steering_controller sends today) ARE clamped and
  // counted: shaping them on the Pi is roadmap step 5.
  // (a velocity STEP is not inside the limits: it needs infinite acceleration, and the clamp rightly acts on it)
  // References are functions of the REAL time of the cycle, as JTC samples its trajectory at the controller
  // manager's cycle time (a stream built on a nominal 10 ms grid while the loop really jitters is not smooth).
  const uint64_t t_start = greenhouse_robot_hardware::host_now_us();
  for (int k = 0; k < 330; ++k) {
    const double te = (greenhouse_robot_hardware::host_now_us() - t_start) * 1e-6;
    const double tt = std::min(1.5, te), ph = M_PI * tt / 1.5;                     // cosine blends, 1.5 s
    const double q = 0.15 * (1 - std::cos(ph)), qd = te < 1.5 ? 0.15 * M_PI / 1.5 * std::sin(ph) : 0.0;
    // steering over 3 s: 10 deg in 1.5 s would need the nut at 9.1 mm/s, above its 8.3 mm/s planning limit
    const double f = 0.5 * (1 - std::cos(M_PI * std::min(3.0, te) / 3.0));
    const double v = std::min(2.0, 1.0 * te);                                       // 1 rad/s^2 wheel ramp
    C("shoulder_joint/position", q); C("shoulder_joint/velocity", qd);
    C("rear_right_wheel_joint/velocity", v); C("rear_left_wheel_joint/velocity", v);
    const double sf = gh_hw::nut_from_single_track(f * d10);
    C("front_left_steering_joint/position", gh_hw::left_from_nut(sf)); C("front_right_steering_joint/position", gh_hw::right_from_nut(sf));
    cycle();
    if (std::getenv("GH_DEBUG")) {std::printf("k %d off %.0f delay %.0f clamp %g q %.5f en %g qd %g wd %g\n", k, S("esp32/clock_offset_us"), S("esp32/link_delay_us"), S("esp32/clamp_axes"), S("shoulder_joint/position"), S("esp32/enabled"), S("esp32/queue_depth"), S("esp32/watchdog"));}
    if (std::getenv("GH_DEBUG")) {
      auto * ft = dynamic_cast<greenhouse_robot_hardware::FakeTransport *>(sys.transport(kSensorBoard));
      const auto & ax = ft->esp().core().axis(gh_hw::STEER_NUT);
      std::printf("   nut p %.6f v %.6f vmax %.6f amax %.4f clamped %d\n", ax.lim.p, ax.lim.v, gh_hw::kAxes[3].v_max, gh_hw::kAxes[3].a_max, ax.lim.clamped);
    }
    if (S("esp32/clamp_axes") != 0.0) {ADD_FAILURE() << "cycle " << k << ": clamped axes mask " << S("esp32/clamp_axes"); break;}
  }
  EXPECT_NEAR(S("shoulder_joint/position"), 0.3, 2e-3);
  EXPECT_NEAR(S("front_left_steering_joint/position"), dl, 2e-3);
  EXPECT_NEAR(S("front_right_steering_joint/position"), dr, 2e-3);
  EXPECT_NEAR(S("rear_left_wheel_joint/velocity"), 2.0, 0.05);
  EXPECT_GT(S("rear_left_wheel_joint/position"), 1.5);
  EXPECT_EQ(S("left_blade_joint/position"), S("right_blade_joint/position"));
  EXPECT_EQ(S("esp32/clamp_count"), 0.0) << "references inside the planning limits must never be clamped";

  // steering command past the right soft limit: the nut stops at the limit
  for (int k = 0; k < 300; ++k) {C("front_left_steering_joint/position", -0.6); C("front_right_steering_joint/position", -0.6); cycle();}
  EXPECT_NEAR(S("front_left_steering_joint/position"), gh_hw::left_from_nut(gh_hw::kAxes[gh_hw::STEER_NUT].lower), 2e-3);

  ASSERT_EQ(sys.on_deactivate(st), hi::CallbackReturn::SUCCESS);
  ASSERT_EQ(sys.on_cleanup(st), hi::CallbackReturn::SUCCESS);
}

// ---- two ESP32s (sim_results/two_esp32/RULES.md, 2026-12-15) ------------------------------------------------------------------------
#include <atomic>
#include <memory>

#include "greenhouse_robot_hardware/pty_port.hpp"


namespace
{
hi::HardwareInfo two_board_info()
{
  hi::HardwareInfo h = robot_info();
  for (int b = 0; b < gh_hw::kNumBoards; ++b) {                     // one gpio block per ESP32 (motors.yaml hardware.boards)
    hi::ComponentInfo g; g.name = std::string("esp32_") + gh_hw::kBoardName[b]; g.type = "gpio";
    for (const char * s : {"link_ok", "enabled", "estop", "fault", "fault_code", "clock_offset_us"}) {hi::InterfaceInfo i; i.name = s; g.state_interfaces.push_back(i);}
    h.gpios.push_back(g);
  }
  for (const char * s : {"estop", "fault_code", "kingpin_ok"}) {hi::InterfaceInfo i; i.name = s; h.gpios[0].state_interfaces.push_back(i);}
  hi::ComponentInfo imu; imu.name = "imu"; imu.type = "sensor";
  for (const char * s : {"orientation.w", "angular_velocity.x", "angular_velocity.y", "angular_velocity.z", "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"}) {
    hi::InterfaceInfo i; i.name = s; imu.state_interfaces.push_back(i);
  }
  h.sensors = {imu};
  return h;
}
struct Robot
{
  GreenhouseRobotSystem sys; rclcpp_lifecycle::State st; std::vector<hi::StateInterface> states; std::vector<hi::CommandInterface> cmds;
  const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.01); const rclcpp::Time t0{0, 0, RCL_STEADY_TIME};
  bool init(const hi::HardwareInfo & h) {if (sys.on_init(h) != hi::CallbackReturn::SUCCESS) {return false;} states = sys.export_state_interfaces(); cmds = sys.export_command_interfaces(); return true;}
  bool start() {return init(two_board_info()) && sys.on_configure(st) == hi::CallbackReturn::SUCCESS && sys.on_activate(st) == hi::CallbackReturn::SUCCESS;}
  double S(const std::string & n) {for (auto & s : states) {if (s.get_name() == n) {return s.get_value();}} ADD_FAILURE() << n; return 0.0;}
  void C(const std::string & n, double v) {for (auto & c : cmds) {if (c.get_name() == n) {c.set_value(v); return;}} ADD_FAILURE() << n;}
  // one 100 Hz cycle; false when read or write reports an error
  bool cycle()
  {
    const bool ok = sys.read(t0, dt) == hi::return_type::OK && sys.write(t0, dt) == hi::return_type::OK;
    std::this_thread::sleep_for(std::chrono::milliseconds(10)); return ok;
  }
  void cycles(int n) {for (int k = 0; k < n; ++k) {ASSERT_TRUE(cycle()) << "cycle " << k;}}
  gh_hw::FakeEsp32 & esp(int b) {return fake(b).esp();}
  greenhouse_robot_hardware::FakeTransport & fake(int b) {return *dynamic_cast<greenhouse_robot_hardware::FakeTransport *>(sys.transport(b));}
  // the firmware's own state, advanced to now (not what the Pi last heard)
  bool enabled(int b) {return esp(b).core().enabled();}
  void request(double mode) {C("esp32/mode_request", mode); ASSERT_TRUE(cycle()); C("esp32/mode_request", 0.0);}
};
}  // namespace

TEST(TwoEsp32, B2_SwappedOrSharedPortsAreRefused)
{
  if (gh_hw::kNumBoards < 2) {GTEST_SKIP() << "one ESP32 since 2026-12-18 (motors.yaml hardware.boards)";}
  const std::string prefix = "/tmp/gh_two_esp32_test_" + std::to_string(getpid());
  greenhouse_robot_hardware::PtyPort port[2]; std::atomic<bool> stop{false};
  ASSERT_TRUE(port[0].open(prefix + "_arm")); ASSERT_TRUE(port[1].open(prefix + "_base"));
  std::thread boards([&]() {
    gh_hw::FakeEsp32 esp[2] = {gh_hw::FakeEsp32(1000, true, kArmBoard), gh_hw::FakeEsp32(5000000, true, kSensorBoard)}; uint8_t buf[4096];
    while (!stop) {
      for (int b = 0; b < 2; ++b) {
        const size_t n = port[b].read(buf, sizeof(buf)); if (n) {esp[b].receive(buf, n, greenhouse_robot_hardware::host_now_us());}
        const size_t k = esp[b].poll(greenhouse_robot_hardware::host_now_us(), buf, sizeof(buf)); if (k) {port[b].write(buf, k);}
      }
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
  });
  auto configure = [&](const std::string & arm, const std::string & base) {
    hi::HardwareInfo h = two_board_info(); h.hardware_parameters = {{"transport", "serial"}, {"port_arm", prefix + arm}, {"port_base", prefix + base}};
    Robot r; return r.init(h) && r.sys.on_configure(r.st) == hi::CallbackReturn::SUCCESS;
  };
  EXPECT_FALSE(configure("_base", "_arm")) << "swapped cables";
  EXPECT_FALSE(configure("_arm", "_arm")) << "the same port twice";
  EXPECT_TRUE(configure("_arm", "_base")) << "positive control: the right ports connect through the real serial path";
  stop = true; boards.join();
}

TEST(TwoEsp32, B3_ASilentBoardStopsTheOther)
{
  if (gh_hw::kNumBoards < 2) {GTEST_SKIP() << "one ESP32 since 2026-12-18 (motors.yaml hardware.boards)";}
  for (int silent : {0, 1}) {
    Robot r; ASSERT_TRUE(r.start()); r.cycles(20); const int other = 1 - silent;
    ASSERT_TRUE(r.enabled(0) && r.enabled(1));
    r.fake(silent).set_silent(true);
    bool ok = true; int n = 0; while (ok && n < 60) {ok = r.cycle(); ++n;}
    EXPECT_FALSE(ok) << "the plugin reports the lost board"; EXPECT_LE(n, 30) << "link_timeout is 200 ms";
    EXPECT_FALSE(r.enabled(other)) << "the board that still answers is held at once";
  }
}

// step 4 rule I9 (sim_results/imu_model/RULES.md): the IMU is the base board's, and an old sample is never passed on as a fresh one
TEST(TwoEsp32, I9_ImuComesFromTheBaseBoardAndGoesInvalidWithIt)
{
  if (gh_hw::kNumBoards < 2) {GTEST_SKIP() << "one ESP32 since 2026-12-18 (motors.yaml hardware.boards)";}
  for (int silent : {kArmBoard, kSensorBoard}) {
    Robot r; ASSERT_TRUE(r.start()); r.cycles(20);
    EXPECT_NEAR(r.S("imu/linear_acceleration.z"), 9.81, 1e-5); EXPECT_EQ(r.S("imu/angular_velocity.z"), 0.0);
    EXPECT_TRUE(std::isnan(r.S("imu/orientation.w"))) << "orientation is not measured";
    r.fake(silent).set_silent(true); for (int k = 0; k < 8; ++k) {r.cycle();}                   // 80 ms, still inside the 200 ms link timeout
    EXPECT_EQ(std::isnan(r.S("imu/linear_acceleration.z")), silent == kSensorBoard) << "silent board " << silent;
    for (int k = 0; k < 30; ++k) {r.cycle();}                                                   // past the timeout: read() returns early with an error
    EXPECT_EQ(std::isnan(r.S("imu/linear_acceleration.z")), silent == kSensorBoard) << "silent board " << silent;
  }
}

TEST(TwoEsp32, B3b_ARestartedBoardStopsTheOther)
{
  if (gh_hw::kNumBoards < 2) {GTEST_SKIP() << "one ESP32 since 2026-12-18 (motors.yaml hardware.boards)";}
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20);
  r.esp(1).reboot(greenhouse_robot_hardware::host_now_us());
  bool ok = true; int n = 0; while (ok && n < 60) {ok = r.cycle(); ++n;}
  EXPECT_FALSE(ok); EXPECT_LE(n, 5); EXPECT_FALSE(r.enabled(0));
}

TEST(TwoEsp32, B4_EstopOrFaultOnOneBoardStopsBoth)
{
  if (gh_hw::kNumBoards < 2) {GTEST_SKIP() << "one ESP32 since 2026-12-18 (motors.yaml hardware.boards)";}
  for (int b : {0, 1}) {
    Robot r; ASSERT_TRUE(r.start()); r.cycles(20); const int other = 1 - b; ASSERT_TRUE(r.enabled(0) && r.enabled(1));
    r.esp(b).set_estop(true); r.cycles(4);
    EXPECT_FALSE(r.enabled(0)); EXPECT_FALSE(r.enabled(1)) << "within 4 cycles (about 40 ms; the rule is 50)"; EXPECT_EQ(r.S("esp32/estop"), 1.0); EXPECT_EQ(r.S("esp32/enabled"), 0.0);
    EXPECT_EQ(r.S(std::string("esp32_") + gh_hw::kBoardName[b] + "/estop"), 1.0); EXPECT_EQ(r.S(std::string("esp32_") + gh_hw::kBoardName[other] + "/estop"), 0.0);
    r.request(1.0); r.cycles(5); EXPECT_FALSE(r.enabled(0) || r.enabled(1)) << "ENABLE is refused while the button is pressed";
    r.esp(b).set_estop(false); r.cycles(30); EXPECT_FALSE(r.enabled(0) || r.enabled(1)) << "releasing never re-enables";
    r.request(1.0); r.cycles(30); EXPECT_TRUE(r.enabled(0) && r.enabled(1)) << "ENABLE starts both again";
  }
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20);
  r.esp(0).inject_slip(gh_hw::SHOULDER, -20.0); r.cycles(4);
  EXPECT_EQ(r.S("esp32_arm/fault_code"), gh_hw::F_STEP_LOSS_SHOULDER); EXPECT_EQ(r.S("esp32/fault_code"), gh_hw::F_STEP_LOSS_SHOULDER);
  EXPECT_FALSE(r.enabled(1)) << "an arm fault stops the base";
}

TEST(TwoEsp32, B5_BoardsRunOnTheirOwnClocks)
{
  if (gh_hw::kNumBoards < 2) {GTEST_SKIP() << "one ESP32 since 2026-12-18 (motors.yaml hardware.boards)";}
  Robot r; ASSERT_TRUE(r.start()); r.cycles(30);
  EXPECT_NEAR(r.S("esp32_base/clock_offset_us") - r.S("esp32_arm/clock_offset_us"), 6419754.0, 2000.0);
  EXPECT_EQ(r.S("esp32/clamp_count"), 0.0); EXPECT_EQ(r.S("esp32/enabled"), 1.0);
}

// step 5 rules U2 and U3 (sim_results/motion_quality/RULES.md): after an interruption the base follows on from where it is
TEST(TwoEsp32, U2_U3_BaseRestartsFromTheMeasuredStateAfterAnInterruption)
{
  const gh_hw::AxisConfig & d = gh_hw::kAxes[gh_hw::DRIVE]; const double mm = 0.40 / (d.a_max / gh_hw::kLimitMargin) * 1000.0;   // mm per rad of wheel
  auto planned = [](Robot & r) {return r.esp(kSensorBoard).core().axis(gh_hw::DRIVE).lim;};
  auto wheels = [](Robot & r, double v) {r.C("rear_right_wheel_joint/velocity", v); r.C("rear_left_wheel_joint/velocity", v);};
  for (int stall_ms : {500, 20}) {
    Robot r; ASSERT_TRUE(r.start()); r.cycles(20); wheels(r, 2.0); r.cycles(120);
    EXPECT_NEAR(planned(r).v, 2.0, 0.05);
    std::this_thread::sleep_for(std::chrono::milliseconds(stall_ms));
    double lo = 1e9, v_max = 0.0, p = -1e9, v_min = 1e9;
    for (int k = 0; k < 120; ++k) {
      ASSERT_TRUE(r.cycle()); const auto l = planned(r); if (k > 0) {lo = std::min(lo, l.p - p);} p = l.p; v_max = std::max(v_max, l.v); v_min = std::min(v_min, l.v);
    }
    EXPECT_GE(lo * mm, -1.0) << "stall " << stall_ms << " ms: never backwards"; EXPECT_LE(v_max, 2.0 * 1.10) << "stall " << stall_ms << " ms: no catching up";
    if (stall_ms == 20) {EXPECT_GE(v_min, 1.9) << "normal jitter does not restart the drive";} else {EXPECT_LE(v_min, 0.5) << "positive control: the long stall did stop it";}
    EXPECT_NEAR(planned(r).v, 2.0, 0.05);
  }
  // stopped by the E-stop, command still on: after ENABLE it starts from rest where it stands
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20); wheels(r, 2.0); r.cycles(120);
  r.esp(kSensorBoard).set_estop(true); r.cycles(80); const double stood = planned(r).p;
  r.esp(kSensorBoard).set_estop(false); r.cycles(20); r.request(1.0);
  double v_max = 0.0, lo = 1e9; for (int k = 0; k < 120; ++k) {ASSERT_TRUE(r.cycle()); v_max = std::max(v_max, planned(r).v); lo = std::min(lo, planned(r).p);}
  EXPECT_GE((lo - stood) * mm, -1.0); EXPECT_LE(v_max, 2.0 * 1.10); EXPECT_NEAR(planned(r).v, 2.0, 0.05);
}

// step 5, part F: the setpoint stamp is the sampling time given by sample_clock_controller, however late write() runs
TEST(TwoEsp32, SetpointsAreStampedWithTheSamplingTime)
{
  for (bool exact : {true, false}) {
    hi::HardwareInfo h = two_board_info(); hi::InterfaceInfo i; i.name = "sample_time"; h.gpios[0].command_interfaces.push_back(i);
    Robot r; ASSERT_TRUE(r.init(h)); ASSERT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_activate(r.st), hi::CallbackReturn::SUCCESS);
    r.cycles(20); const double c0 = r.S("esp32/clamp_count"), w = 2.0, A = 0.25;         // peak 0.5 rad/s, 1.0 rad/s2: far inside the limits
    const auto t0 = std::chrono::system_clock::now();
    for (int k = 0; k < 150; ++k) {
      ASSERT_EQ(r.sys.read(r.t0, r.dt), hi::return_type::OK);
      std::this_thread::sleep_for(std::chrono::microseconds(k % 2 ? 900 : 100));         // the controllers run at a varying time after read()
      const auto now = std::chrono::system_clock::now(); const double t = std::chrono::duration<double>(now - t0).count();
      r.C("shoulder_joint/position", A * (1 - std::cos(w * t))); r.C("shoulder_joint/velocity", A * w * std::sin(w * t));
      r.C("esp32/sample_time", exact ? std::chrono::duration<double>(now.time_since_epoch()).count() : 0.0);
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      ASSERT_EQ(r.sys.write(r.t0, r.dt), hi::return_type::OK); std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }
    if (exact) {EXPECT_EQ(r.S("esp32/clamp_count") - c0, 0.0);} else {EXPECT_GT(r.S("esp32/clamp_count") - c0, 0.0) << "positive control: an estimated stamp does clamp";}
  }
}

// Review 2026-12-22 (N1): a stop leaves the old target in the arm controller. After ENABLE (or after a homing) the arm must stay where it is
// until the controller gives a command that starts there (a new plan), instead of driving to the old target by itself, without a plan.
namespace
{
void sweepShoulder(Robot & r, double from, double to, double s, double until = 1e9)   // cosine blend at the real time of each cycle
{
  const uint64_t t0 = greenhouse_robot_hardware::host_now_us();
  for (double t = 0.0; t < std::min(s, until) + 0.1; t = (greenhouse_robot_hardware::host_now_us() - t0) * 1e-6) {
    if (t > until) {return;}
    const double u = std::min(1.0, t / s);
    r.C("shoulder_joint/position", from + (to - from) * 0.5 * (1 - std::cos(M_PI * u)));
    r.C("shoulder_joint/velocity", u < 1.0 ? (to - from) * 0.5 * M_PI / s * std::sin(M_PI * u) : 0.0);
    ASSERT_TRUE(r.cycle());
  }
}
}  // namespace

TEST(ArmAfterAStop, WaitsForANewPlanAfterAnEstop)
{
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20);
  sweepShoulder(r, 0.0, 0.3, 1.5, 0.7);                                                  // the E-stop comes in the middle of the motion
  r.esp(kArmBoard).set_estop(true); r.C("shoulder_joint/position", 0.3); r.C("shoulder_joint/velocity", 0.0); r.cycles(20);
  const double stood = r.S("shoulder_joint/position"); ASSERT_GT(stood, 0.05); ASSERT_LT(stood, 0.25);
  r.esp(kArmBoard).set_estop(false); r.cycles(10); r.request(1.0); r.cycles(100);
  EXPECT_EQ(r.S("esp32/enabled"), 1.0);
  EXPECT_NEAR(r.S("shoulder_joint/position"), stood, 2e-3) << "the old target must not start a motion by itself";
  sweepShoulder(r, r.S("shoulder_joint/position"), 0.3, 1.5); r.cycles(20);               // a new plan starts where the arm is: it is followed
  EXPECT_NEAR(r.S("shoulder_joint/position"), 0.3, 2e-3);
}

TEST(ArmAfterAStop, WaitsForANewPlanAfterHoming)
{
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20);
  r.request(2.0); r.cycles(5); r.C("shoulder_joint/position", 0.25); r.C("shoulder_joint/velocity", 0.0); r.cycles(5);   // held; an old target stays behind
  r.request(1.0); r.cycles(5); r.request(3.0); r.cycles(60);                             // enabled, homed (0.3 s in the fake)
  ASSERT_EQ(r.S("esp32/position_valid_arm"), 1.0); const double home = r.S("shoulder_joint/position"); r.cycles(80);
  EXPECT_NEAR(r.S("shoulder_joint/position"), home, 2e-3); EXPECT_LT(std::fabs(home), 0.05) << "homing itself must not follow the old target either";
}

TEST(ArmAfterAStop, AllFourJointsAreReleasedTogether)
{
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20);
  r.esp(kArmBoard).set_estop(true); r.cycles(5); r.C("wrist_pitch_joint/position", 0.4); r.cycles(5);
  r.esp(kArmBoard).set_estop(false); r.cycles(5); r.request(1.0); r.cycles(20);
  sweepShoulder(r, r.S("shoulder_joint/position"), 0.2, 1.0);                             // the shoulder command is fresh, the wrist command is still the old one
  EXPECT_NEAR(r.S("shoulder_joint/position"), 0.0, 2e-3) << "a path is only valid with all its joints";
  EXPECT_NEAR(r.S("wrist_pitch_joint/position"), 0.0, 2e-3);
}

TEST(ArmAfterAStop, AStaleShearCloseIsNotCarriedOnButOpeningIsAllowed)
{
  const double open = gh_hw::kAxes[gh_hw::SHEAR].upper;
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20); r.C("right_blade_joint/position", open); r.cycles(80);
  ASSERT_NEAR(r.S("right_blade_joint/position"), open, 5e-3);
  r.esp(kArmBoard).set_estop(true); r.cycles(3); r.C("right_blade_joint/position", 0.0); r.cycles(5);
  r.esp(kArmBoard).set_estop(false); r.cycles(5); r.request(1.0); r.cycles(80);
  EXPECT_NEAR(r.S("right_blade_joint/position"), open, 5e-3) << "the jaws must not close by themselves";
  r.C("right_blade_joint/position", open); r.cycles(5); r.C("right_blade_joint/position", 0.0); r.cycles(80);
  EXPECT_NEAR(r.S("right_blade_joint/position"), 0.0, 5e-3) << "after an open command the shear works again";
  r.esp(kArmBoard).set_estop(true); r.cycles(5); r.C("right_blade_joint/position", open); r.esp(kArmBoard).set_estop(false); r.cycles(5); r.request(1.0); r.cycles(80);
  EXPECT_NEAR(r.S("right_blade_joint/position"), open, 5e-3) << "opening is the safe direction";
}

TEST(SteeringEncoders, SE5_ThePiReportsTheMeasuredKingpinAngles)
{
  if (!gh_hw::kHasKingpinEncoders) {GTEST_SKIP() << "no kingpin encoders in motors.yaml";}
  Robot r; ASSERT_TRUE(r.start()); r.cycles(30);
  const double table = r.S("front_left_steering_joint/position");                         // ideal encoders: equal to the linkage table
  r.esp(kSensorBoard).kingpin_offset(1, 0.5 * gh_hw::kKingpinMismatch); r.cycles(20);   // the left encoder reads half a limit more (no fault)
  EXPECT_NEAR(r.S("front_left_steering_joint/position") - table, 0.5 * gh_hw::kKingpinMismatch, 2 * M_PI / (gh_hw::kKingpinCpr * gh_hw::kKingpinGear) + 1e-9)
    << "the reported angle follows the encoder, not the table of the executed nut";
  EXPECT_EQ(r.S("esp32/kingpin_ok"), 1.0);
}

// ---- a lost serial link comes back, always into HOLD (review recommendation 8, 2026-12-22) ------------------------------------------
namespace
{
// one fake ESP32 on a pseudo-terminal: the real SerialTransport, and a board that keeps running while the cable is out
struct Cable
{
  greenhouse_robot_hardware::PtyPort port; gh_hw::FakeEsp32 esp{1234567, true, 0}; std::atomic<bool> out{false}, stop{false}; std::atomic<bool> enabled{false}; std::atomic<double> shoulder{0.0}; std::thread th;
  explicit Cable(const std::string & link)
  {
    EXPECT_TRUE(port.open(link));
    th = std::thread([this]() {
      uint8_t b[4096];
      while (!stop) {
        const uint64_t now = greenhouse_robot_hardware::host_now_us(); const size_t n = port.read(b, sizeof(b)); if (n && !out) {esp.receive(b, n, now);}
        const size_t k = esp.poll(now, b, sizeof(b)); if (k && !out) {port.write(b, k);}
        enabled = esp.core().enabled(); shoulder = esp.core().axis(gh_hw::SHOULDER).lim.p; std::this_thread::sleep_for(std::chrono::microseconds(500));
      }
    });
  }
  ~Cable() {stop = true; th.join();}
};
bool lose(Robot & r) {bool ok = true; for (int n = 0; ok && n < 60; ++n) {ok = r.cycle();} return !ok;}
}  // namespace

TEST(LostLink, IsCleanedUpAndCanBeConfiguredAgain)
{
  if (gh_hw::kNumBoards > 1) {GTEST_SKIP() << "written for one ESP32";}
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20); ASSERT_TRUE(r.enabled(0));
  r.fake(0).set_silent(true); ASSERT_TRUE(lose(r));
  r.C("esp32/mode_request", 1.0);                                                   // an ENABLE that came during the outage
  ASSERT_EQ(r.sys.on_error(r.st), hi::CallbackReturn::SUCCESS) << "SUCCESS = unconfigured; anything else is final and needs a restart of the program";
  EXPECT_EQ(r.sys.transport(0), nullptr) << "the port must be closed, otherwise the cable comes back under another name";
  ASSERT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_activate(r.st), hi::CallbackReturn::SUCCESS);
  r.cycles(30); r.C("esp32/mode_request", 0.0); EXPECT_FALSE(r.enabled(0)) << "a link that came back never enables the robot"; EXPECT_EQ(r.S("esp32/enabled"), 0.0); EXPECT_EQ(r.S("esp32/link_ok"), 1.0);
  r.request(1.0); r.cycles(10); EXPECT_TRUE(r.enabled(0)) << "a person or the mission does";
}

TEST(LostLink, ABoardThatKeptRunningIsPutInHoldAndDoesNotMove)
{
  if (gh_hw::kNumBoards > 1) {GTEST_SKIP() << "written for one ESP32";}
  const std::string link = "/tmp/gh_lost_link_" + std::to_string(getpid()); Cable cable(link);
  hi::HardwareInfo h = two_board_info(); h.hardware_parameters["transport"] = "serial"; h.hardware_parameters[std::string("port_") + gh_hw::kBoardName[0]] = link;
  Robot r; ASSERT_TRUE(r.init(h)); ASSERT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_activate(r.st), hi::CallbackReturn::SUCCESS);
  r.cycles(20); ASSERT_TRUE(cable.enabled);
  cable.out = true; ASSERT_TRUE(lose(r)); ASSERT_TRUE(cable.enabled) << "the board did not hear the HOLD: it still counts as enabled (its watchdog holds it)";
  r.C("shoulder_joint/position", 0.4);                                              // the arm controller still has an old target
  ASSERT_EQ(r.sys.on_error(r.st), hi::CallbackReturn::SUCCESS);
  EXPECT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::ERROR) << "the cable is still out"; ASSERT_EQ(r.sys.on_error(r.st), hi::CallbackReturn::SUCCESS) << "and that can be tried again";
  cable.out = false; ASSERT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_activate(r.st), hi::CallbackReturn::SUCCESS);
  r.C("shoulder_joint/position", 0.4); r.cycles(30); EXPECT_FALSE(cable.enabled); EXPECT_NEAR(cable.shoulder, 0.0, 1e-3);
  r.request(1.0); r.cycles(30); EXPECT_TRUE(cable.enabled); EXPECT_NEAR(cable.shoulder, 0.0, 1e-3) << "the old target is not driven to";
}

TEST(LostLink, ARestartedBoardComesBackWithoutAPosition)
{
  if (gh_hw::kNumBoards > 1) {GTEST_SKIP() << "written for one ESP32";}
  hi::HardwareInfo h = two_board_info(); h.hardware_parameters["fake_start_homed"] = "false";
  Robot r; ASSERT_TRUE(r.init(h)); ASSERT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_activate(r.st), hi::CallbackReturn::SUCCESS); r.cycles(5);
  r.request(3.0); r.cycles(60); ASSERT_EQ(r.S("esp32/position_valid_arm"), 1.0);
  r.esp(0).reboot(greenhouse_robot_hardware::host_now_us()); ASSERT_TRUE(lose(r));
  ASSERT_EQ(r.sys.on_error(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_activate(r.st), hi::CallbackReturn::SUCCESS);
  r.cycles(10); EXPECT_EQ(r.S("esp32/position_valid_arm"), 0.0) << "the operator must home the arm again"; EXPECT_EQ(r.S("esp32/enabled"), 0.0);
}

// Pulling the USB cable makes the WRITE fail first. After the error Humble leaves the controllers running on the last values (seen in
// test_real_reconnect.py), so without this the status topic goes on saying "link ok, enabled" and the safety supervisor calls the robot healthy.
TEST(LostLink, APulledCableIsInTheStatusAtOnce)
{
  if (gh_hw::kNumBoards > 1) {GTEST_SKIP() << "written for one ESP32";}
  const std::string link = "/tmp/gh_pulled_" + std::to_string(getpid()); auto cable = std::make_unique<Cable>(link);
  hi::HardwareInfo h = two_board_info(); h.hardware_parameters["transport"] = "serial"; h.hardware_parameters[std::string("port_") + gh_hw::kBoardName[0]] = link;
  Robot r; ASSERT_TRUE(r.init(h)); ASSERT_EQ(r.sys.on_configure(r.st), hi::CallbackReturn::SUCCESS); ASSERT_EQ(r.sys.on_activate(r.st), hi::CallbackReturn::SUCCESS);
  r.cycles(20); ASSERT_EQ(r.S("esp32/link_ok"), 1.0); ASSERT_EQ(r.S("esp32/enabled"), 1.0);
  ASSERT_EQ(r.sys.read(r.t0, r.dt), hi::return_type::OK); cable.reset();                       // between read and write
  EXPECT_EQ(r.sys.write(r.t0, r.dt), hi::return_type::ERROR);
  EXPECT_EQ(r.S("esp32/link_ok"), 0.0); EXPECT_EQ(r.S("esp32/enabled"), 0.0);
}

TEST(LostLink, ASilentBoardIsInTheStatusAfterTheTimeout)
{
  if (gh_hw::kNumBoards > 1) {GTEST_SKIP() << "written for one ESP32";}
  Robot r; ASSERT_TRUE(r.start()); r.cycles(20); r.fake(0).set_silent(true); ASSERT_TRUE(lose(r));
  EXPECT_EQ(r.S("esp32/link_ok"), 0.0); EXPECT_EQ(r.S("esp32/enabled"), 0.0);
}
