// Error model of a low-cost MEMS IMU (roadmap step 4, docs/rnd/2026-12-16/STEP4_IMU_DESIGN.md). Input: the exact rate [rad/s] and
// specific force [m/s^2] in the body frame, once per firmware tick. Output: what the chip's registers would give, in the same units.
// Order: mounting angle, scale, bias (constant + random walk), white noise, saturation, low-pass filter, quantisation.
// No MuJoCo and no ROS in this header. The same seed gives the same output.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>

namespace gh_sim
{

using Vec3 = std::array<double, 3>;

struct ImuChannel                 // one sensor (gyro or accelerometer), SI units
{
  double range = 1e9;             // saturation, +-
  double lsb = 0.0;               // one count; 0 = no quantisation
  double noise_density = 0.0;     // unit / sqrt(Hz), one-sided
  double bias = 0.0;              // constant, same on the three axes
  double bias_walk = 0.0;         // unit / sqrt(s)
  double scale_error = 0.0;       // 0.01 = reads 1 % too much
};

struct ImuParams
{
  ImuChannel gyro, accel;
  double mount_error = 0.0;       // rad, about each axis (x, then y, then z)
  double lowpass_hz = 0.0;        // first order; 0 = off
  uint64_t seed = 1;
};

class ImuModel
{
public:
  ImuParams p;
  void init(const ImuParams & params)
  {
    p = params; rng_.seed(p.seed); g_ = Chan{}; a_ = Chan{}; first_ = true;
    const double c = std::cos(p.mount_error), s = std::sin(p.mount_error);
    // body -> sensor: transpose of Rz Ry Rx with equal angles
    const double R[3][3] = {{c * c, c * s * s - s * c, c * s * c + s * s}, {s * c, s * s * s + c * c, s * s * c - c * s}, {-s, c * s, c * c}};
    for (int i = 0; i < 3; ++i) {for (int j = 0; j < 3; ++j) {Rt_[i][j] = R[j][i];}}
  }
  void step(const Vec3 & rate, const Vec3 & force, double dt)
  {
    gyro = channel(p.gyro, g_, rotate(rate), dt); accel = channel(p.accel, a_, rotate(force), dt); first_ = false;
  }
  Vec3 gyro{}, accel{};           // the last sample

private:
  struct Chan {Vec3 walk{}, y{};};
  Vec3 rotate(const Vec3 & v) const
  {
    Vec3 o{}; for (int i = 0; i < 3; ++i) {for (int j = 0; j < 3; ++j) {o[i] += Rt_[i][j] * v[j];}} return o;
  }
  Vec3 channel(const ImuChannel & c, Chan & s, const Vec3 & in, double dt)
  {
    const double a = p.lowpass_hz > 0.0 ? 1.0 - std::exp(-2.0 * M_PI * p.lowpass_hz * dt) : 1.0; Vec3 out{};
    for (int i = 0; i < 3; ++i) {
      s.walk[i] += c.bias_walk * std::sqrt(dt) * n_(rng_);
      const double x = std::clamp(in[i] * (1.0 + c.scale_error) + c.bias + s.walk[i] + c.noise_density * std::sqrt(0.5 / dt) * n_(rng_), -c.range, c.range);
      s.y[i] = first_ ? x : s.y[i] + a * (x - s.y[i]);
      out[i] = c.lsb > 0.0 ? c.lsb * std::round(s.y[i] / c.lsb) : s.y[i];
    }
    return out;
  }
  std::mt19937_64 rng_; std::normal_distribution<double> n_; Chan g_, a_; double Rt_[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; bool first_ = true;
};

}  // namespace gh_sim
