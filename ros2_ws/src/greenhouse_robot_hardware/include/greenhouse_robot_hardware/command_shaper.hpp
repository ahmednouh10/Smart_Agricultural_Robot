// Smooth commands on the Pi (roadmap step 5, docs/rnd/2026-12-16/STEP5_MOTION_DESIGN.md): the ESP32 only has to follow, its clamp stays a safety net.
#pragma once

#include <algorithm>
#include <cmath>

namespace greenhouse_robot_hardware
{
constexpr double kRestartGap = 0.06;       // s, 2 x the 30 ms buffer: after a longer Pi gap the ESP32 has braked, the old target is stale
constexpr double kNutRamp = 0.03;          // s from rest to the nut planning speed (CANDIDATE)
constexpr double kDriveSoftStart = 0.2;    // s over which the drive acceleration builds up when speeding up (CANDIDATE); braking is never softened

// Speed command -> ramped speed and its integral, so the position never runs ahead of what the wheels may do.
struct VelocityRamp
{
  double p = 0.0, v = 0.0, a = 0.0;
  void restart(double pos, double vel) {p = pos; v = vel; a = 0.0;}
  void step(double v_cmd, double amax, double dt, double soft_start = 0.0)
  {
    const double dv = v_cmd - v;
    const bool faster = dv * v >= 0.0 && std::fabs(v_cmd) > std::fabs(v);          // away from rest; everything else is braking
    const double lim = faster && soft_start > 0.0 ? std::min(amax, a + amax / soft_start * dt) : amax;
    const double v_new = v + std::clamp(dv, -lim * dt, lim * dt);
    a = faster ? std::fabs(v_new - v) / dt : 0.0;                                  // what is applied now; the next step may add a little
    p += 0.5 * (v + v_new) * dt; v = v_new;
  }
};

// Position command -> trapezoidal move that stops on the target.
struct PositionRamp
{
  double p = 0.0, v = 0.0;
  void restart(double pos) {p = pos; v = 0.0;}
  void step(double target, double vmax, double amax, double dt)
  {
    const double e = target - p, dv = amax * dt;
    if (std::fabs(v) <= dv && std::fabs(e) <= 0.5 * dv * dt) {p = target; v = 0.0; return;}
    // largest speed at the end of this step from which the rest of the way is enough to brake
    const double left = std::max(0.0, std::fabs(e) - 0.5 * std::copysign(1.0, e) * v * dt);
    const double v_stop = std::min(vmax, -0.5 * dv + std::sqrt(0.25 * dv * dv + 2.0 * amax * left));
    const double v_new = std::clamp(std::copysign(std::max(0.0, v_stop), e), v - dv, v + dv);
    p += 0.5 * (v + v_new) * dt; v = v_new;
  }
};
}  // namespace greenhouse_robot_hardware
