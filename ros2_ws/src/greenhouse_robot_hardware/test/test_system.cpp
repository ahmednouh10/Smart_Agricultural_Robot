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
      auto * ft = dynamic_cast<greenhouse_robot_hardware::FakeTransport *>(sys.transport());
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
