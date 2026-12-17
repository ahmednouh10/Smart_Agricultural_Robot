// Firmware-in-the-loop checks on toy mechanics (virtual 1 kHz clock, the real FirmwareCore): U5 microstep quantisation of the step
// target, U10d servo 50 Hz latch, U12 DriveLoop on the DC model with a rigid vehicle (RULES.md section 3).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <random>
#include <vector>

#include "greenhouse_esp32_sim/dc_drive_model.hpp"
#include "greenhouse_robot_hardware/firmware_core.hpp"

using namespace gh_hw;

namespace
{
struct Clock
{
  FirmwareCore core; uint64_t t = 1000000; uint64_t next_cmd = 0;
  // ideal encoders on the arm steppers (the real ones come from the plant): counts of the executed steps
  void encoders()
  {
    for (int i = LIFT; i <= ELBOW; ++i) {core.set_encoder(i, static_cast<int32_t>(std::llround(core.axis(i).step_pos() * kAxes[i].counts_per_unit)));}
    core.set_encoder(WRIST_PITCH, static_cast<int32_t>(std::lround(core.axis(WRIST_PITCH).servo_target() * kAxes[WRIST_PITCH].counts_per_unit)));   // student 2026-12-15
  }
  void enable()
  {
    CommandMsg c; c.host_time_us = t; c.t_exec_us = t; c.mode = ModeRequest::ENABLE; for (auto & a : c.axis) {a.cmd = AxisCmd::TRACK;} core.on_command(c, t);
  }
  // reference function: ref(axis, t_exec_s) -> (pos, vel)
  using Ref = std::function<void(int, double, double &, double &)>;
  void send(const Ref & ref)
  {
    CommandMsg c; c.host_time_us = t; c.t_exec_us = t + static_cast<uint64_t>(kLeadTime * 1e6); c.mode = ModeRequest::NONE;
    for (int i = 0; i < kNumAxes; ++i) {double p = 0, v = 0; ref(i, c.t_exec_us * 1e-6, p, v); c.axis[i].cmd = AxisCmd::TRACK; c.axis[i].ref = static_cast<float>(p); c.axis[i].ref_dot = static_cast<float>(v);}
    core.on_command(c, t);
  }
};
}  // namespace

TEST(Loop, U5_MicrostepQuantisation)
{
  Clock k; const double home[3] = {0.0, 0.0, 0.0}; k.core.homed_arm(home); k.core.homed_steer(0.0); k.enable();
  const double spu = kAxes[SHOULDER].steps_per_unit; const double t0 = k.t * 1e-6 + 0.5;
  // 1.0 rad/s after a 0.2 s start, constant velocity: 1527.9 microsteps/rad -> non-integer step rate
  auto ref = [&](int i, double te, double & p, double & v) {if (i == SHOULDER) {const double x = std::max(0.0, te - t0); if (x < 0.5) {p = x * x; v = 2.0 * x;} else {p = x - 0.25; v = 1.0;}} else {p = 0; v = 0;}};
  double worst = 0.0; int64_t last = 0, backwards = 0;
  for (int ms = 0; ms < 2000; ++ms) {
    if (ms % 10 == 0) {k.send(ref);}
    k.encoders(); k.t += 1000; k.core.tick(k.t, 1e-3);
    const double te = k.t * 1e-6 + 1e-3 - 0.0;                                  // reference executes at its stamp: compare at the tick end
    const double xx = std::max(0.0, te - t0), ideal = (xx < 0.5 ? xx * xx : xx - 0.25) * spu;
    const int32_t n = k.core.axis(SHOULDER).step_target();
    if (ms > 600) {worst = std::max(worst, std::fabs(n - ideal));}
    if (n < last) {++backwards;} last = n;
  }
  EXPECT_LE(worst, 1.0 + 1e-9) << "electrical reference error [microsteps] against the ideal count";
  EXPECT_EQ(backwards, 0);
  const double expected_after = (k.t * 1e-6 + 1e-3 - t0 - 0.25) * spu;
  EXPECT_LE(std::fabs(k.core.axis(SHOULDER).step_target() - expected_after), 1.5);
}

TEST(Loop, U10d_ServoFrameLatch)
{
  Clock k; const double home[3] = {0, 0, 0}; k.core.homed_arm(home); k.core.homed_steer(0.0); k.enable();
  // pitch ramps at 0.5 rad/s for 3 s. (1) the latched pulse width changes ONLY on 20 ms frame boundaries; (2) a sample-and-hold of a
  // ramp lags the planned value by a latency that sweeps 0..20 ms uniformly over the frame phases: mean 10 ms, max 20 ms
  const double t0 = k.t * 1e-6 + 0.2, v = 0.5, us_per_s = v * kAxes[WRIST_PITCH].pwm_us_per_rad;
  auto ref = [&](int i, double te, double & p, double & vv) {if (i == WRIST_PITCH) {const double x = std::max(0.0, te - t0); p = x < 0.3 ? 0.5 * (v / 0.3) * x * x : v * (x - 0.15); vv = x < 0.3 ? v / 0.3 * x : v;} else {p = 0; vv = 0;}};
  double prev = k.core.servo_pwm_us(WRIST_PITCH), lat_sum = 0.0, lat_max = 0.0; int n = 0; std::vector<int> change_ms; uint64_t t_first = 0;
  for (int ms = 0; ms < 3500; ++ms) {
    k.send(ref); k.encoders(); k.t += 1000; k.core.tick(k.t, 1e-3);
    const double us = k.core.servo_pwm_us(WRIST_PITCH);
    if (us != prev) {if (t_first == 0) {t_first = k.t;} change_ms.push_back(static_cast<int>((k.t - t_first) / 1000)); prev = us;}
    const double planned = kAxes[WRIST_PITCH].pwm_center_us + kAxes[WRIST_PITCH].pwm_us_per_rad * k.core.axis(WRIST_PITCH).lim.p;
    if (ms > 1000 && k.core.axis(WRIST_PITCH).lim.v > 0.49 * 1.0) {const double lat = (planned - us) / us_per_s * 1e3; lat_sum += lat; lat_max = std::max(lat_max, lat); ++n;}
  }
  ASSERT_GT(change_ms.size(), 50u);
  int off = 0; for (int c : change_ms) {if (c % 20 != 0) {++off;}}
  EXPECT_EQ(off, 0) << "pulse width changed between frame boundaries";
  ASSERT_GT(n, 1000);
  EXPECT_NEAR(lat_sum / n, 10.0, 1.5); EXPECT_LE(lat_max, 20.0 + 1.0); EXPECT_GE(lat_max, 18.0);
}

namespace
{
// rigid vehicle on the DC model: carrier angle, mass m on slope theta; returns metrics of a profile run
struct Vehicle
{
  gh_sim::DcDriveModel dc; double m, slope, J, th = 0.0, w = 0.0, blocked_torque = 0.0, r = 0.103;
  Vehicle(double mass, double slope_deg) : m(mass), slope(slope_deg * M_PI / 180.0)
  {
    gh_sim::DcDriveParams p; p.T_s = 0.2644; p.w0 = 5000.0 * 2 * M_PI / 60.0; p.V_nom = 12.0; p.V_bat = 12.6; p.gear = 120.4; p.eta = 0.73 * 0.85; p.L = 1e-3; p.R = 12.0 / 14.0;
    dc.init(p); J = m * r * r + 1.1e-5 * p.gear * p.gear;
  }
  void step(double duty, DriveLoop::Mode mode, double dt)
  {
    const gh_sim::DriveMode dm = mode == DriveLoop::Mode::DRIVE ? gh_sim::DriveMode::DRIVE : mode == DriveLoop::Mode::BRAKE ? gh_sim::DriveMode::BRAKE : gh_sim::DriveMode::COAST;
    const double Tw = dc.step(dt, duty, dm, w, w);
    const double crr = 0.10 * m * 9.81 * std::cos(slope) * r * std::tanh(w / 0.02), grade = m * 9.81 * std::sin(slope) * r;
    double T = 2 * Tw - crr - grade;
    if (blocked_torque > 0.0) {w = 0.0; return;}
    w += dt * T / J; th += dt * w;
  }
};

struct Result {double v_over = 0, ramp_err = 0, ss_err = 0, stop_err_counts = 0, max_duty = 0; bool ok = true;};

// trapezoid in carrier rad: accelerate at a, cruise at vmax until distance D - braking distance, decelerate
void profile(double t, double a, double vmax, double D, double & p, double & v)
{
  const double tr = vmax / a, dr = 0.5 * a * tr * tr, tc = (D - 2 * dr) / vmax, T = 2 * tr + tc;
  if (t <= 0) {p = 0; v = 0;} else if (t < tr) {p = 0.5 * a * t * t; v = a * t;}
  else if (t < tr + tc) {p = dr + vmax * (t - tr); v = vmax;}
  else if (t < T) {const double s = T - t; p = D - 0.5 * a * s * s; v = a * s;} else {p = D; v = 0;}
}

Result run(double mass, double slope_deg, double v_lin, double dist_m, double settle_s)
{
  Result R; Vehicle veh(mass, slope_deg); Clock k; k.enable();
  const double rw = 0.103, vmax = v_lin / rw, a = 0.4 / rw, D = dist_m / rw, t0 = k.t * 1e-6 + 0.3, cpu = kAxes[DRIVE].counts_per_unit;
  const double T_total = 2 * vmax / a + (D - vmax * vmax / a) / vmax;
  auto ref = [&](int i, double te, double & p, double & v) {if (i == DRIVE) {profile(te - t0, a, vmax, D, p, v);} else {p = 0; v = 0;}};
  double vref_prev = 0; (void)vref_prev;
  int ramp_n = 0; double ramp_sum = 0.0, v_peak = 0.0, ss_sum = 0.0; int ss_n = 0;
  const int N = static_cast<int>((0.3 + T_total + 0.03 + settle_s) * 1000);
  for (int ms = 0; ms < N; ++ms) {
    if (ms % 10 == 0) {k.send(ref);}
    if (std::getenv("GH_DEBUG") && ms % 100 == 0) {std::printf("t %.2f vref %.3f w %.3f e_cnt %.1f duty %.3f\n", ms * 1e-3 - 0.33, k.core.axis(DRIVE).lim.v, veh.w, (k.core.axis(DRIVE).lim.p - veh.th) * cpu, k.core.drive_duty());}
    k.core.set_wheel_counts(static_cast<int32_t>(std::floor(veh.th * cpu)), static_cast<int32_t>(std::floor(veh.th * cpu))); k.core.set_battery(12.6);
    k.encoders(); k.t += 1000; k.core.tick(k.t, 1e-3);
    for (int s = 0; s < 2; ++s) {veh.step(k.core.drive_duty(), k.core.drive_mode(), 5e-4);}
    const double tt = ms * 1e-3 - 0.3 - 0.03; R.max_duty = std::max(R.max_duty, std::fabs(k.core.drive_duty()));
    const double vl = k.core.axis(DRIVE).lim.v;
    v_peak = std::max(v_peak, veh.w);
    if (tt > 0.4 && tt < vmax / a - 0.1) {ramp_sum = std::max(ramp_sum, std::fabs(veh.w - vl)); ++ramp_n;}
    if (tt > vmax / a + 1.0 && tt < T_total - vmax / a - 0.5) {ss_sum += std::fabs(veh.w - vmax); ++ss_n;}
  }
  R.v_over = (v_peak - vmax) / vmax; R.ramp_err = ramp_sum / vmax; R.ss_err = ss_n ? ss_sum / ss_n : 0.0;
  R.stop_err_counts = (veh.th - D) * cpu;
  return R;
}
}  // namespace

TEST(Loop, U12_DriveLoopTracksStopsAndDoesNotWindUp)
{
  for (double m : {35.6, 47.9}) {
    for (double slope : {0.0, 5.0}) {
      const Result r = run(m, slope, 0.2, 1.0, 3.0);
      SCOPED_TRACE("mass " + std::to_string(m) + " slope " + std::to_string(slope));
      EXPECT_LE(r.v_over, 0.10) << "speed overshoot (RULES amendment A5: 10 %)";
      EXPECT_LE(r.ramp_err, 0.05) << "ramp tracking error (fraction of the speed step), with the acceleration feed-forward";
      EXPECT_LE(r.stop_err_counts, 3.0); EXPECT_GE(r.stop_err_counts, -3.0);   // RULES amendment A5: 3 counts (1 mm), not 1
      EXPECT_LT(r.max_duty, 1.0 + 1e-9);
    }
  }
}

TEST(Loop, U12_NoWindupAfterSaturation)
{
  // full tanks on the 5 deg slope, 0.3 m/s needs duty > 1 (9.04 N m / 19.75 + 0.67 = 1.12): saturated for 5 s. Anti-windup: the
  // integral term stays bounded by i_limit and does not keep growing while the duty is saturated; the position error the loop acts on
  // is clamped (no lunge)
  Vehicle veh(47.9, 5.0); Clock k; k.enable(); const double rw = 0.103, cpu = kAxes[DRIVE].counts_per_unit; const double t0 = k.t * 1e-6 + 0.3;
  double p_ref = 0.0, last_t = t0, I2 = 0.0, I5 = 0.0, max_I = 0.0, max_duty = 0.0; const double v_set = 0.3 / rw;
  auto vfun = [&](double tx) {return std::min(std::max(0.0, tx - t0) * 0.4 / rw, v_set);};
  auto ref = [&](int i, double te, double & p, double & v) {if (i == DRIVE) {p = p_ref; v = vfun(te);} else {p = 0; v = 0;}};
  for (int ms = 0; ms < 5500; ++ms) {
    if (ms % 10 == 0) {const double te = k.t * 1e-6 + kLeadTime; p_ref += vfun(te) * std::max(0.0, te - last_t); last_t = te; k.send(ref);}
    k.core.set_wheel_counts(static_cast<int32_t>(std::floor(veh.th * cpu)), static_cast<int32_t>(std::floor(veh.th * cpu))); k.core.set_battery(12.6);
    k.encoders(); k.t += 1000; k.core.tick(k.t, 1e-3);
    for (int s = 0; s < 2; ++s) {veh.step(k.core.drive_duty(), k.core.drive_mode(), 5e-4);}
    const double I = k.core.drive_loop().integral_duty(); max_I = std::max(max_I, std::fabs(I)); max_duty = std::max(max_duty, std::fabs(k.core.drive_duty()));
    if (ms == 2000) {I2 = I;} if (ms == 5000) {I5 = I;}
  }
  EXPECT_LE(max_I, kDriveLoop.i_limit + 1e-9);
  EXPECT_LE(max_duty, 1.0 + 1e-9);
  EXPECT_LE(I5 - I2, 0.02) << "the integral term keeps winding up while the duty is saturated";
  EXPECT_GT(veh.th, 1.0);                                                    // it did move (not blocked)
}
