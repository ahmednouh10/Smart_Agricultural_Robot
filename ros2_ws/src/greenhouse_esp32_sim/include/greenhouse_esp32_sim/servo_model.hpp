// Hobby servo plant (MG995 wrist pitch, FT5835M shear): the pulse width latched at the 50 Hz frame sets a target angle; an
// internal proportional loop with a deadband drives a DC motor (stall torque, no-load speed, shorted-motor damping), plus
// gear-train Coulomb friction. No feedback to the firmware. STEP3_DESIGN.md section 4.2.
#pragma once
#include <algorithm>
#include <cmath>

namespace gh_sim
{

struct ServoParams
{
  double T_s = 1.18;            // stall torque at the joint [N m]
  double w_nl = 6.545;          // no-load speed [rad/s]
  double deadband_us = 2.5;     // +- us
  double e_sat = 0.0873;        // error [rad] for full motor voltage
  double gear_friction = 0.05;  // N m
  double center_us = 1500.0, us_per_rad = 636.6;   // firmware calibration
  double scale_error = 0.0, offset_us = 0.0;       // servo's own mapping vs the firmware calibration
  int dir = 1;
  double output_inertia = 0.0;  // kg m^2 added to the joint (the caller sets it as armature)
};

class ServoModel
{
public:
  ServoParams p;
  double u = 0.0, torque_out = 0.0, e = 0.0;   // diagnostics
  void init(const ServoParams & params) {p = params; u = torque_out = e = 0.0;}
  double target_angle(double pulse_us) const
  {
    return p.dir * (pulse_us - p.center_us - p.offset_us) / (p.us_per_rad * (1.0 + p.scale_error));
  }
  double deadband_rad() const {return p.deadband_us / (p.us_per_rad * (1.0 + p.scale_error));}
  // joint torque for the joint at theta with speed omega and the latched pulse width
  double torque(double theta, double omega, double pulse_us)
  {
    e = target_angle(pulse_us) - theta;
    const double eff = std::max(0.0, std::fabs(e) - deadband_rad()) * (e < 0 ? -1.0 : 1.0);
    u = std::clamp(eff / p.e_sat, -1.0, 1.0);
    double T = p.T_s * (u - omega / p.w_nl);
    T = std::clamp(T, -p.T_s, p.T_s);
    T -= p.gear_friction * std::tanh(omega / 0.05);
    torque_out = T; return T;
  }
};

}  // namespace gh_sim
