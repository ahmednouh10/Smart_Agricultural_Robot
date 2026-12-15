// Honest stepper-motor plant (NEMA 17 17HS8401S through a TB6600): electrical-angle sin-law torque, pull-out torque falling
// with speed, microstep quantisation of the commanded angle, standstill current, detent, rotor inertia, belt/screw
// coupling stiffness and backlash, Coulomb transmission friction proportional to the load (efficiency), step loss in whole
// electrical cycles (4 full steps) that follows from the periodic sin law. STEP3_DESIGN.md section 4.1.
// No MuJoCo and no ROS in this header: the unit tests drive it with a toy mechanical load.
//
// Two couplings to the joint (see the design note, deviation D1):
//  * rigid   (k_c = 0): the rotor is the joint (theta = K q). Its inertia J_r K^2 is armature of the joint (set by the caller),
//            friction and electromagnetic damping are returned as extra IMPLICIT joint damping (MuJoCo dof_damping), the
//            electrical torque as an explicit joint force. Used for the lift and the steering nut, whose magnetic spring
//            referred to the joint is very stiff.
//  * elastic (k_c > 0): the rotor is a separate state integrated at sub-steps (implicit damping), coupled to the joint by a
//            spring-damper with backlash; the mean coupling force of the sub-steps is returned. Used for the belts.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gh_sim
{

struct StepperParams
{
  double T_h = 0.52;            // holding torque [N m]
  double N_r = 50.0;            // electrical cycles per revolution (full steps / 4)
  int full_steps = 200; int mu = 16;
  double w0 = 83.8;             // pull-out zero speed [rad/s]: T_po = T_h (1 - |w|/w0)
  double zeta = 0.10;           // rotor damping ratio at standstill
  double T_det = 0.02;          // detent torque [N m]
  double I_standby = 1.0, standby_after = 0.5;   // standstill current factor after standby_after s without pulses
  double J_r = 5.4e-6;          // rotor inertia [kg m^2]
  double K = 3.0;               // motor rad per joint unit
  double eta = 1.0;             // transmission efficiency (forward)
  double k_c = 0.0;             // coupling stiffness at the joint [N/m or N m/rad]; 0 = rigid
  double zeta_c = 0.05;         // coupling damping ratio
  double backlash = 0.0;        // lost motion half width [joint units] (elastic only)
  double w_eps = 0.01;          // friction smoothing speed [rad/s]
  double dt_sub_max = 5e-5;     // largest rotor sub-step [s]
  double cpr = 0.0;             // encoder counts per motor revolution (0 = none)
  int dir = 1;                  // output polarity
  bool hold_on_estop = false;
  double step_angle() const {return 2.0 * M_PI / (full_steps * static_cast<double>(mu));}   // motor rad per microstep
  double c_f() const {return eta >= 1.0 ? 0.0 : 1.0 / eta - 1.0;}                           // Coulomb loss factor
  double c_e() const {return 2.0 * zeta * std::sqrt(T_h * N_r * J_r);}                       // rotor electromagnetic damping
  bool rigid() const {return k_c <= 0.0;}
};

class StepperModel
{
public:
  StepperParams p;
  // ---- state --------------------------------------------------------------------------------------------------------
  double th = 0.0, w = 0.0;     // rotor angle / speed [rad, rad/s] (elastic; rigid: mirrored from the joint)
  int64_t n = 0;                // microsteps emitted so far (pulse counter)
  double idle = 0.0;            // time since the last pulse [s]
  // diagnostics of the last step
  double tau_el = 0.0, delta = 0.0, T_po = 0.0, F_joint = 0.0;

  void init(const StepperParams & params, double q0, int64_t n0)
  {
    p = params; n = n0; th = p.K * q0; w = 0.0; idle = 0.0; tau_el = delta = F_joint = 0.0; T_po = p.T_h; load_est_ = 0.0; wf_ = 0.0;
  }
  double th_ref(int64_t pulses) const {return p.dir * pulses * p.step_angle();}
  double th_ref() const {return th_ref(n);}
  double current_factor() const {return idle > p.standby_after ? p.I_standby : 1.0;}
  static double g(double w, double w0) {return std::max(0.0, 1.0 - std::fabs(w) / w0);}
  // electrical + detent torque on the rotor (no damping terms) for a rotor at theta with speed w and reference angle thr
  double torque(double theta, double speed, double thr, bool driver_on) const
  {
    double t = -p.T_det * std::sin(p.N_r * theta);
    if (driver_on) {t += p.T_h * current_factor() * g(speed, p.w0) * std::sin(p.N_r * (thr - theta));}
    return t;
  }
  // slip bookkeeping (truth only): whole electrical cycles by which the rotor lags the commanded angle
  long slip_cycles() const {return std::lround((th_ref() - th) * p.N_r / (2.0 * M_PI));}
  double slip_full_steps() const {return 4.0 * slip_cycles();}
  int32_t counts() const
  {
    return p.cpr > 0.0 ? static_cast<int32_t>(std::floor(p.dir * th * p.cpr / (2.0 * M_PI))) : 0;
  }
  double joint_pos_from_rotor() const {return th / p.K;}
  double load_estimate() const {return load_est_;}   // |force of the rest of the system on the joint| used by the friction law of the last rigid step (diagnostic)

  // ---- rigid coupling: one call per physics step ---------------------------------------------------------------------
  struct Rigid {double force; double damping;};
  // q, qd: joint state at the start of the step; load_est: |force of the rest of the system on the joint| (everything except this
  // motor and the damping returned here: gravity, contacts, constraints, URDF damping), joint units, for the friction law; returns the explicit joint force and the extra implicit joint damping to use for this step
  Rigid rigid_step(double dt, int64_t n_end, bool driver_on, double q, double qd, double load_est)
  {
    const int64_t n_old = n;
    if (n_end != n) {idle = 0.0;} else {idle += dt;}
    field_speed(th_ref(n_end) - th_ref(n), dt);
    n = n_end; th = p.K * q; w = p.K * qd; load_est_ = load_est;
    const double thr = th_ref();
    // the physics step is long against the pulse period at speed: average the electrical torque over sub-samples of the commanded
    // angle (integer pulses, linear in time) and of the joint motion, so a step of many pulses does not alias the field
    // The rotor-motion extrapolation acts as numerical damping (k dt / 2), so it is blended in between 10 and 30 rad/s (95-290 rpm), where
    // synchronous running, not resonant ringing, is what matters.
    constexpr int NS = 8; double tau_sum = 0.0; const double blend = std::clamp((std::fabs(w) - 10.0) / 20.0, 0.0, 1.0);
    for (int j = 0; j < NS; ++j) {
      const int64_t nj = n_old + static_cast<int64_t>(std::floor(static_cast<double>(n_end - n_old) * (j + 1) / NS + 1e-12));
      tau_sum += torque(p.K * (q + blend * qd * dt * (j + 0.5) / NS), w, th_ref(nj), driver_on);
    }
    tau_el = tau_sum / NS; delta = thr - th; T_po = p.T_h * current_factor() * g(w, p.w0);
    const double x = w / p.w_eps, tanhc = std::fabs(x) < 1e-6 ? 1.0 : std::tanh(x) / x;
    const double c_fr = p.c_f() * std::fabs(load_est) / (p.K * p.w_eps) * tanhc;           // friction as damping at the rotor
    F_joint = p.K * (tau_el + p.c_e() * wf_);                   // damping acts on the slip speed (rotor - field), not on the field speed
    return {F_joint, (p.c_e() + c_fr) * p.K * p.K};
  }

  // ---- elastic coupling: integrate the rotor over dt while the joint moves as q0 + qd0 t -----------------------------------
  // returns the mean elastic force on the joint over the step [joint units]
  double elastic_step(double dt, int64_t n_end, bool driver_on, double q0, double qd0)
  {
    const int64_t n_start = n;
    const double wc = std::sqrt(p.k_c / (p.J_r * p.K * p.K)), wm = std::sqrt(p.T_h * p.N_r / p.J_r);
    const double dts = std::min(p.dt_sub_max, 0.2 / std::max(wc, wm));
    const int J = std::max(1, static_cast<int>(std::ceil(dt / dts))); const double h = dt / J;
    const double c_c = 2.0 * p.zeta_c * std::sqrt(p.k_c * p.J_r * p.K * p.K);
    double Fsum = 0.0;
    for (int j = 1; j <= J; ++j) {
      const int64_t nj = n_start + static_cast<int64_t>(std::floor(static_cast<double>(n_end - n_start) * j / J + 1e-12));
      if (nj != n) {idle = 0.0;} else {idle += h;}
      field_speed(th_ref(nj) - th_ref(n), h);
      n = nj;
      const double thr = th_ref(), q = q0 + qd0 * h * j;
      const double xc = th / p.K - q, xe = xc - std::clamp(xc, -p.backlash, p.backlash);
      const bool in_gap = std::fabs(xc) < p.backlash;
      const double F = p.k_c * xe + (in_gap ? 0.0 : c_c * (w / p.K - qd0));
      tau_el = torque(th, w, thr, driver_on);
      const double x = w / p.w_eps, tanhc = std::fabs(x) < 1e-6 ? 1.0 : std::tanh(x) / x;
      const double c_fr = p.c_f() * std::fabs(F) / (p.K * p.w_eps) * tanhc;
      const double tau_net = tau_el + p.c_e() * wf_ - F / p.K;
      w = (w + h * tau_net / p.J_r) / (1.0 + h * (p.c_e() + c_fr) / p.J_r);
      th += h * w; Fsum += F;
    }
    F_joint = Fsum / J; delta = th_ref() - th; T_po = p.T_h * current_factor() * g(w, p.w0);
    return F_joint;
  }

private:
  // speed of the rotating field (commanded angle), low-pass filtered (5 ms) because the pulses are integers
  void field_speed(double dth, double dt) {wf_ += (dth / dt - wf_) * dt / (5e-3 + dt);}
  double load_est_ = 0.0, wf_ = 0.0;
};

}  // namespace gh_sim
