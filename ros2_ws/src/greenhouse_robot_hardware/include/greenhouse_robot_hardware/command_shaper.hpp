// Smooth commands on the Pi (roadmap step 5, docs/rnd/2026-12-16/STEP5_MOTION_DESIGN.md): the ESP32 only has to follow, its clamp stays a safety net.
#pragma once

#include <algorithm>
#include <cmath>

namespace greenhouse_robot_hardware
{
constexpr double kRestartGap = 0.06;       // s, 2 x the 30 ms buffer: after a longer Pi gap the ESP32 has braked, the old target is stale
constexpr double kNutRamp = 0.1;           // s from rest to the nut planning speed (CANDIDATE)

// Speed command -> ramped speed and its integral, so the position never runs ahead of what the wheels may do.
struct VelocityRamp
{
  double p = 0.0, v = 0.0;
  void restart(double pos, double vel) {p = pos; v = vel;}
  void step(double v_cmd, double amax, double dt)
  {
    const double v_new = v + std::clamp(v_cmd - v, -amax * dt, amax * dt);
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
