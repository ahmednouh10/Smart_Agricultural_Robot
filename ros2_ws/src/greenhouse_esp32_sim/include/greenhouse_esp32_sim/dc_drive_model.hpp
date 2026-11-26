// SG775125000-60K drive: duty -> voltage -> DC-motor torque line (stall torque and no-load speed from the datasheet),
// first-order current lag, 60.2:1 gearbox x 2:1 final drive with Coulomb losses (efficiency), open differential (equal torque
// split, the motor sees the mean wheel speed). STEP3_DESIGN.md section 4.3. The rotor inertia is armature of the
// differential tendon in the MJCF (caller).
#pragma once
#include <algorithm>
#include <cmath>

namespace gh_sim
{

struct DcDriveParams
{
  double T_s = 0.2644;          // bare motor stall torque [N m]
  double w0 = 523.6;            // bare motor no-load speed [rad/s] at V_nom
  double V_nom = 12.0, V_bat = 12.6;
  double gear = 120.4;          // gearbox 60.2 x final drive 2
  double eta = 0.62;            // gearbox 0.73 x drivetrain 0.85
  double L = 1e-3, R = 12.0 / 14.0;   // winding inductance, resistance (V_nom / stall current)
  double rotor_inertia = 1.1e-5;
  double w_eps = 5.0;           // rad/s (motor shaft): smoothing of the loss direction
  double c_f() const {return 1.0 / eta - 1.0;}
};

enum class DriveMode : int { DRIVE = 0, BRAKE = 1, COAST = 2 };

class DcDriveModel
{
public:
  DcDriveParams p;
  double T_m = 0.0, T_cmd = 0.0, w_m = 0.0;   // motor torque (filtered), commanded, motor-shaft speed
  void init(const DcDriveParams & params) {p = params; T_m = T_cmd = w_m = 0.0;}
  // returns the torque on EACH rear wheel [N m]; w_r, w_l = rear wheel speeds [rad/s] (positive forward)
  double step(double dt, double duty, DriveMode mode, double w_r, double w_l, double v_bat = -1.0)
  {
    const double Vb = v_bat > 0.0 ? v_bat : p.V_bat;
    w_m = p.gear * 0.5 * (w_r + w_l);
    switch (mode) {
      case DriveMode::DRIVE: T_cmd = p.T_s * (std::clamp(duty, -1.0, 1.0) * Vb / p.V_nom - w_m / p.w0); break;
      case DriveMode::BRAKE: T_cmd = -p.T_s * w_m / p.w0; break;           // terminals shorted: back-EMF into the winding
      case DriveMode::COAST: T_cmd = 0.0; break;
    }
    const double tau_e = p.L / p.R; T_m += dt / (tau_e + dt) * (T_cmd - T_m);
    // wheel-side total torque: T_w = gear T_m / (1 + c_f sigma), sigma = +1 when the motor drives the load, -1 when it is driven
    const double sigma = std::tanh((T_m >= 0.0 ? w_m : -w_m) / p.w_eps + 3.0);   // +1 motoring (also at stall: datasheet stall torque includes the gearbox efficiency), -1 driven
    const double T_total = p.gear * T_m / (1.0 + p.c_f() * sigma);
    return 0.5 * T_total;
  }
};

}  // namespace gh_sim
