// Step 4 rules I4 (noise), I5 (bias, scale), I6 (saturation, quantisation), I7 (repeatable), PC2. sim_results/imu_model/RULES.md
#include <gtest/gtest.h>
#include <vector>
#include "greenhouse_esp32_sim/imu_model.hpp"
using gh_sim::ImuModel; using gh_sim::ImuParams; using gh_sim::Vec3;
namespace
{
constexpr double kDt = 1e-3, kDeg = M_PI / 180.0;
struct Stat {double mean, sd;};
Stat stat(const std::vector<double> & v)
{
  double m = 0, s = 0; for (double x : v) {m += x;} m /= v.size(); for (double x : v) {s += (x - m) * (x - m);} return {m, std::sqrt(s / (v.size() - 1))};
}
std::vector<double> run(const ImuParams & p, const Vec3 & rate, const Vec3 & force, int n, int axis, bool gyro)
{
  ImuModel m; m.init(p); std::vector<double> v; for (int k = 0; k < n; ++k) {m.step(rate, force, kDt); if (k > 1000) {v.push_back(gyro ? m.gyro[axis] : m.accel[axis]);}} return v;
}
double expected_sd(double density, double fc) {return density * std::sqrt(fc * M_PI / 2.0);}     // noise bandwidth of a first-order filter
}  // namespace

TEST(ImuModel, I4_NoiseMatchesDensityAndFilter)
{
  ImuParams p; p.lowpass_hz = 42; p.gyro.noise_density = 0.005 * kDeg; p.accel.noise_density = 400e-6 * 9.81;
  for (int ax = 0; ax < 3; ++ax) {
    EXPECT_NEAR(stat(run(p, {}, {}, 200000, ax, true)).sd / expected_sd(p.gyro.noise_density, 42), 1.0, 0.15);
    EXPECT_NEAR(stat(run(p, {}, {}, 200000, ax, false)).sd / expected_sd(p.accel.noise_density, 42), 1.0, 0.15);
  }
}
TEST(ImuModel, PC2_AWrongFilterIsDetected)
{
  ImuParams p; p.lowpass_hz = 5; p.gyro.noise_density = 0.005 * kDeg;
  EXPECT_GT(std::fabs(stat(run(p, {}, {}, 200000, 2, true)).sd / expected_sd(p.gyro.noise_density, 42) - 1.0), 0.15);
}
TEST(ImuModel, I5_BiasAndScaleAreRecovered)
{
  ImuParams p; p.lowpass_hz = 42; p.gyro.bias = 1.0 * kDeg; p.gyro.scale_error = 0.01; p.accel.bias = 0.05 * 9.81; p.accel.scale_error = 0.01;
  const double g0 = stat(run(p, {0, 0, 0}, {}, 5000, 2, true)).mean, g1 = stat(run(p, {0, 0, 0.5}, {}, 5000, 2, true)).mean;
  EXPECT_NEAR(g0 / p.gyro.bias, 1.0, 0.02); EXPECT_NEAR(((g1 - g0) / 0.5 - 1.0) / 0.01, 1.0, 0.02);
  const double a0 = stat(run(p, {}, {0, 0, 0}, 5000, 2, false)).mean, a1 = stat(run(p, {}, {0, 0, 9.81}, 5000, 2, false)).mean;
  EXPECT_NEAR(a0 / p.accel.bias, 1.0, 0.02); EXPECT_NEAR(((a1 - a0) / 9.81 - 1.0) / 0.01, 1.0, 0.02);
}
TEST(ImuModel, I6_SaturatesAndQuantises)
{
  ImuParams p; p.gyro.range = 250 * kDeg; p.gyro.lsb = kDeg / 131.0; p.gyro.noise_density = 0.005 * kDeg;
  for (double x : run(p, {0, 0, 10.0}, {}, 5000, 2, true)) {EXPECT_LE(x, p.gyro.range + 1e-12);}
  for (double x : run(p, {0, 0, 0.123}, {}, 5000, 2, true)) {EXPECT_NEAR(x / p.gyro.lsb, std::round(x / p.gyro.lsb), 1e-6);}
}
TEST(ImuModel, I7_SameSeedSameOutput)
{
  ImuParams p; p.gyro.noise_density = 0.005 * kDeg; const auto a = run(p, {}, {}, 3000, 0, true), b = run(p, {}, {}, 3000, 0, true); EXPECT_EQ(a, b);
  p.seed = 2; EXPECT_NE(a, run(p, {}, {}, 3000, 0, true));
}
TEST(ImuModel, MountingAngleTiltsGravity)      // sensor turned by +e about each axis: gravity (+z up) shows on x as -sin, on y as +cos sin
{
  ImuParams p; p.mount_error = 1.0 * kDeg; const double s = std::sin(p.mount_error), c = std::cos(p.mount_error);
  EXPECT_NEAR(stat(run(p, {}, {0, 0, 9.81}, 2000, 0, false)).mean, -9.81 * s, 1e-9); EXPECT_NEAR(stat(run(p, {}, {0, 0, 9.81}, 2000, 1, false)).mean, 9.81 * c * s, 1e-9);
  EXPECT_NEAR(stat(run(p, {}, {0, 0, 9.81}, 2000, 2, false)).mean, 9.81 * c * c, 1e-9);
}
