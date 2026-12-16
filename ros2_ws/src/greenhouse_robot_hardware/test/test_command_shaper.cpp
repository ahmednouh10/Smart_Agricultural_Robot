// Step 5 rules U1 and U4 (sim_results/motion_quality/RULES.md): the ramps the Pi puts on the base commands.
#include <gtest/gtest.h>

#include "greenhouse_robot_hardware/command_shaper.hpp"
#include "greenhouse_robot_hardware/hw_config.hpp"

using namespace greenhouse_robot_hardware;

TEST(CommandShaper, U1_SpeedRamp)
{
  const double a = gh_hw::kAxes[gh_hw::DRIVE].a_max / gh_hw::kLimitMargin, R = 0.40 / a, dt = 0.01;   // R: metres per rad of wheel
  VelocityRamp r; double prev_v = 0.0, prev_p = 0.0;
  auto run = [&](double v_mps, int n) {
    for (int k = 0; k < n; ++k) {
      r.step(v_mps / R, a, dt);
      EXPECT_LE(std::fabs(r.v - prev_v) / dt * R, 0.40 + 1e-9);
      if (v_mps > 0.0) {EXPECT_GE(r.p, prev_p - 1e-12);}
      prev_v = r.v; prev_p = r.p;
    }
  };
  run(0.3, 200); EXPECT_NEAR(r.v * R, 0.3, 1e-12);
  const double p0 = r.p; run(0.0, 200); EXPECT_EQ(r.v, 0.0);
  EXPECT_NEAR((r.p - p0) * R, 0.3 * 0.3 / (2 * 0.40), 0.02 * 0.1125) << "stop distance";
  const double p1 = r.p; run(0.0, 100); EXPECT_EQ(r.p, p1) << "no roll-back after a stop";
  run(-0.3, 200); EXPECT_NEAR(r.v * R, -0.3, 1e-12);
}

TEST(CommandShaper, U4_SteeringTrapezoid)
{
  const auto & n = gh_hw::kAxes[gh_hw::STEER_NUT]; const double v = n.v_max / gh_hw::kLimitMargin, a = v / kNutRamp, dt = 0.01;
  PositionRamp r; double prev_v = 0.0, lo = 0.0, hi = 0.0;
  auto run = [&](double target, int cycles) {
    lo = hi = r.p;
    for (int k = 0; k < cycles; ++k) {
      const double p = r.p; r.step(target, v, a, dt);
      EXPECT_LE(std::fabs(r.v), v * (1 + 1e-9)); EXPECT_LE(std::fabs(r.v - prev_v) / dt, a * (1 + 1e-9)) << "cycle " << k;
      EXPECT_LE(std::fabs(r.p - p) / dt, v * (1 + 1e-9)); prev_v = r.v; lo = std::min(lo, r.p); hi = std::max(hi, r.p);
    }
  };
  run(n.upper, 600); EXPECT_NEAR(r.p, n.upper, 1e-6); EXPECT_LE(hi, n.upper + 1e-6);
  run(n.lower, 150);                                                 // reversed half-way
  run(n.upper, 900); EXPECT_NEAR(r.p, n.upper, 1e-6); EXPECT_LE(hi, n.upper + 1e-6);
  run(n.lower, 900); EXPECT_NEAR(r.p, n.lower, 1e-6); EXPECT_GE(lo, n.lower - 1e-6);
  for (double d : {1e-7, 1e-6, 1e-5, 1e-4, 1e-3}) {const double t = r.p + d; run(t, 200); EXPECT_NEAR(r.p, t, 1e-6) << d; EXPECT_LE(hi, t + 1e-6) << d;}
}
