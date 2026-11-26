// Unit checks U1-U4, U6-U8b of the stepper model against analytic expectations (RULES.md section 3), on a toy 1-DOF joint
// integrated like MuJoCo's implicitfast (explicit forces, implicit damping), dt = 0.5 ms.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "greenhouse_esp32_sim/stepper_model.hpp"

using gh_sim::StepperModel;
using gh_sim::StepperParams;

namespace
{
StepperParams base_params()
{
  StepperParams p; p.T_h = 0.52; p.N_r = 50; p.mu = 16; p.w0 = 83.8; p.J_r = 5.4e-6; p.K = 3.0; p.eta = 1.0; p.T_det = 0.0; p.zeta = 0.10;
  return p;
}

// toy joint: M (incl. armature for the rigid case), base damping b, external force Fext
struct Toy
{
  StepperModel st; double M, b, q = 0.0, qd = 0.0, Fext = 0.0, dt = 5e-4, load = 0.0; int64_t n = 0; bool on = true;
  double qacc = 0.0;
  Toy(const StepperParams & p, double Mload, double bdamp, double dt_ = 5e-4) : M(Mload), b(bdamp), dt(dt_)
  {
    st.init(p, 0.0, 0); if (p.rigid()) {M += p.J_r * p.K * p.K;}
  }
  void step(int64_t n_end)
  {
    double f = Fext, D = b;
    if (st.p.rigid()) {
      auto r = st.rigid_step(dt, n_end, on, q, qd, std::fabs(Fext - b * qd)); f += r.force; D += r.damping;   // load = everything but the motor
      const double qd_new = (M * qd + dt * f) / (M + dt * D); qacc = (qd_new - qd) / dt;
      qd = qd_new; q += dt * qd;
    } else {
      f += st.elastic_step(dt, n_end, on, q, qd);
      const double qd_new = (M * qd + dt * (f - b * 0.0)) / (M + dt * D); qd = qd_new; q += dt * qd;
    }
    n = n_end;
  }
};
}  // namespace

TEST(Stepper, U1_StaticTorqueIsTheSinLaw)
{
  StepperParams p = base_params(); StepperModel s; s.init(p, 0.0, 0);
  for (double full : {0.0, 0.25, 0.5, 1.0, -0.7, 1.9}) {
    const double delta = full * (M_PI / 2) / p.N_r;                         // full steps lag -> motor rad
    const double t = s.torque(0.0, 0.0, delta, true);
    EXPECT_NEAR(t, p.T_h * std::sin(p.N_r * delta), 0.005 * p.T_h) << full;
  }
  // equilibrium under a constant joint load: T_h sin(N_r delta) = torque
  for (double tau : {0.10, 0.26, 0.50}) {
    Toy t(p, 0.05, 0.0); t.st.p.zeta = 0.3; t.st.init(t.st.p, 0.0, 0);
    for (int i = 0; i < 40000; ++i) {t.Fext = -p.K * tau * std::min(1.0, i / 10000.0); t.step(0);}   // quasi-static ramp (a sudden 96 % step would slip)
    EXPECT_NEAR(t.st.delta * p.N_r, std::asin(tau / p.T_h), 0.01 * std::asin(tau / p.T_h)) << "load " << tau << " delta_el " << t.st.delta * p.N_r;
  }
}

TEST(Stepper, U2_HoldingTorqueIs_T_h)
{
  StepperParams p = base_params(); Toy t(p, 0.05, 0.0); double tau = 0.0; bool slipped = false;
  for (int i = 0; i < 400000 && !slipped; ++i) {
    tau += 0.02 * t.dt; t.Fext = -p.K * tau; t.step(0);                    // slow ramp 0.02 N m/s
    if (std::fabs(t.st.delta) > 2.0 * M_PI / 2 / p.N_r * 1.05) {slipped = true;}   // beyond 2 full steps: past the unstable point
  }
  ASSERT_TRUE(slipped);
  EXPECT_NEAR(tau, p.T_h, 0.01 * p.T_h);
}

TEST(Stepper, U3_PulloutCurve)
{
  StepperParams p = base_params();
  for (double rpm : {0.0, 60.0, 150.0, 300.0, 600.0}) {
    const double w = rpm * 2 * M_PI / 60.0, expect = p.T_h * std::max(0.0, 1.0 - w / p.w0);
    auto holds = [&](double tau) {                                          // does the rotor stay in sync for 2 s at speed w under load tau?
      Toy t(p, 0.05, 0.0); const double step_rate = w / p.step_angle();       // microsteps/s
      t.qd = w / p.K; t.st.init(p, 0.0, 0); t.st.w = w; double pos_steps = 0.0;
      for (int i = 0; i < 8000; ++i) {
        pos_steps += step_rate * t.dt; t.Fext = -p.K * tau * std::min(1.0, i / 2000.0);          // load ramped over 1 s
        t.step(static_cast<int64_t>(std::floor(pos_steps)));
        if (std::labs(t.st.slip_cycles()) >= 1) {return false;}
      }
      return true;
    };
    double lo = 0.0, hi = p.T_h * 1.05;
    for (int it = 0; it < 18; ++it) {const double mid = 0.5 * (lo + hi); if (holds(mid)) {lo = mid;} else {hi = mid;}}
    EXPECT_NEAR(lo, expect, 0.05 * p.T_h) << rpm << " rpm";
  }
}

TEST(Stepper, U4_SlipInWholeElectricalCycles)
{
  StepperParams p = base_params(); std::mt19937 rng(7); std::uniform_real_distribution<double> U(0.0, 1.0);
  int non_integer = 0, wrong_k = 0;
  for (int c = 0; c < 20; ++c) {
    double N = 3.0 + 37.0 * U(rng); while (std::fabs(std::fmod(N, 4.0) - 2.0) < 0.2) {N = 3.0 + 37.0 * U(rng);}
    Toy t(p, 0.05, 0.0); t.st.p.zeta = 0.3; t.st.init(t.st.p, 0.0, 0);
    const int64_t n_end = static_cast<int64_t>(std::llround(N * p.mu));
    // hold the rotor (joint clamped) while the commanded angle advances by N full steps, then release
    for (int i = 0; i < 2000; ++i) {t.qd = 0.0; t.q = 0.0; t.step(n_end * (i + 1) / 2000);}
    for (int i = 0; i < 20000; ++i) {t.step(n_end);}                          // free, 10 s
    const double off_full = (t.st.th_ref() - t.st.th) / (p.step_angle() * p.mu);
    const long k = std::lround(N / 4.0);
    if (std::fabs(off_full - 4.0 * k) > 0.05) {++non_integer;}
    if (t.st.slip_cycles() != k) {++wrong_k;}
  }
  EXPECT_EQ(non_integer, 0); EXPECT_EQ(wrong_k, 0);
  // positive control: lag <= 1.5 full steps never slips
  Toy t(p, 0.05, 0.0); const int64_t n_end = static_cast<int64_t>(1.5 * p.mu);
  for (int i = 0; i < 2000; ++i) {t.qd = 0.0; t.q = 0.0; t.step(n_end * (i + 1) / 2000);}
  for (int i = 0; i < 20000; ++i) {t.step(n_end);}
  EXPECT_EQ(t.st.slip_cycles(), 0);
}

TEST(Stepper, U6_ResonanceAndEnergy)
{
  for (double dt : {5e-4, 2.5e-4}) {
    StepperParams p = base_params(); p.K = 2.0 * M_PI / 0.008; p.zeta = 0.0; p.eta = 1.0; p.w0 = 1e12;   // lift: stiffest case; no speed-dependent torque (tests the integrator)
    Toy t(p, 12.0, 0.0, dt);
    const double th0 = 0.05 / p.N_r;                                         // small electrical angle: linear regime
    t.q = th0 / p.K; t.st.init(p, t.q, 0); t.st.th = th0;
    const double Mtot = t.M, k = p.T_h * p.N_r * p.K * p.K, w_an = std::sqrt(k / Mtot);
    double prev = t.q, tcross = -1, first = -1; int crossings = 0; double Ea = 0.0, Eb = 0.0; int na = 0, nb = 0;
    const int N = static_cast<int>(1.0 / dt), W = static_cast<int>(0.05 / dt);
    for (int i = 0; i < N; ++i) {
      t.step(0);
      if (prev > 0 && t.q <= 0) {const double tc = i * dt; if (first < 0) {first = tc;} else {tcross = tc; ++crossings;}}
      prev = t.q; const double E = 0.5 * Mtot * t.qd * t.qd + 0.5 * k * t.q * t.q;       // semi-implicit Euler: E oscillates, no secular drift
      if (i < W) {Ea += E; ++na;} if (i >= N - W) {Eb += E; ++nb;}
    }
    const double E0 = Ea / na;
    ASSERT_GT(crossings, 5);
    const double period = (tcross - first) / crossings, f_meas = 1.0 / period;
    EXPECT_NEAR(f_meas, w_an / (2 * M_PI), 0.03 * w_an / (2 * M_PI)) << "dt " << dt;
    EXPECT_LT(std::fabs(Eb / nb - E0) / E0, 0.01) << "mean energy drift over 1 s, dt " << dt;
  }
  // damped: the rotor alone (heavy-less rigid joint, armature only) rings down at exp(-zeta w t)
  StepperParams p = base_params(); p.zeta = 0.10; p.w0 = 1e12; p.K = 3.0;
  Toy t(p, 0.0, 0.0, 1e-4); t.M = p.J_r * p.K * p.K; t.q = 0.02 / p.N_r / p.K; t.st.init(p, t.q, 0); t.st.th = 0.02 / p.N_r;
  const double w = std::sqrt(p.T_h * p.N_r / p.J_r), zeta = 0.10; std::vector<double> peaks, times; double prev2 = 0, prev1 = t.q;
  for (int i = 0; i < 3000; ++i) {
    t.step(0); const double v = t.q;
    if (prev1 > prev2 && prev1 > v && prev1 > 0) {peaks.push_back(prev1); times.push_back(i * t.dt);}
    prev2 = prev1; prev1 = v;
  }
  ASSERT_GE(peaks.size(), 4u);
  const double rate = std::log(peaks[1] / peaks.back()) / (times.back() - times[1]);
  EXPECT_NEAR(rate, zeta * w, 0.10 * zeta * w) << "decay rate " << rate << " vs " << zeta * w;
}

TEST(Stepper, U6b_LiftRingingFrequencyAtTheMuJoCoStep)
{
  // the nominal lift (rigid coupling, armature J_r K^2, 12 kg load, default damping and the T8 screw loss): the explicit magnetic spring
  // must ring at sqrt(T_h N_r K^2 / m_eff) within 5 % at the MuJoCo step (0.5 ms, w dt about 0.5) and at half of it
  for (double dt : {5e-4, 2.5e-4}) {
    StepperParams p = base_params(); p.K = 2.0 * M_PI / 0.008; p.eta = 0.64;
    Toy t(p, 12.0, 20.0, dt);                                                 // URDF lift joint damping 20 N s/m
    const double th0 = 0.05 / p.N_r; t.q = th0 / p.K; t.st.init(p, t.q, 0); t.st.th = th0;
    const double k = p.T_h * p.N_r * p.K * p.K, w_an = std::sqrt(k / t.M);
    double prev = t.q, first = -1, last = -1; int crossings = 0;
    for (int i = 0; i < static_cast<int>(0.3 / dt); ++i) {
      t.step(0);
      if (prev > 0 && t.q <= 0) {const double tc = i * dt; if (first < 0) {first = tc;} else {last = tc; ++crossings;}}
      prev = t.q;
    }
    ASSERT_GT(crossings, 4) << "dt " << dt;
    const double f = crossings / (last - first);
    std::printf("U6b dt %.2f ms: measured %.1f Hz, analytic %.1f Hz (%.1f %%), w dt %.2f\n", dt * 1e3, f, w_an / (2 * M_PI), 100.0 * (f / (w_an / (2 * M_PI)) - 1.0), w_an * dt);
    EXPECT_NEAR(f, w_an / (2 * M_PI), 0.05 * w_an / (2 * M_PI)) << "measured " << f << " Hz, analytic " << w_an / (2 * M_PI) << " Hz, w dt = " << w_an * dt;
  }
}

TEST(Stepper, U7_CouplingDeflectionAndBacklash)
{
  StepperParams p = base_params(); p.k_c = 1.0e3; p.zeta_c = 0.3;
  {   // static deflection: joint clamped, rotor held ahead by 0.3 full step
    Toy t(p, 1.0, 0.0); t.st.init(p, 0.0, 0);
    const int64_t n_end = static_cast<int64_t>(0.3 * p.mu * 3);                  // within the elastic range
    for (int i = 0; i < 20000; ++i) {t.q = 0.0; t.qd = 0.0; t.step(n_end);}
    const double F = t.st.F_joint, x = t.st.th / p.K - 0.0;
    ASSERT_GT(std::fabs(F), 1e-3);
    EXPECT_NEAR(x, F / p.k_c, 0.01 * std::fabs(F / p.k_c));
    EXPECT_NEAR(F, p.K * t.st.tau_el, 0.01 * std::fabs(F));                      // statics of the rotor: tau_el = F / K
  }
  for (double b : {2.6e-3, 5.2e-3}) {   // half lost motion b (joint rad): the dead zone seen when the rotor is driven through it
    StepperParams pb = p; pb.backlash = b; Toy t(pb, 1.0, 0.0); t.st.init(pb, 0.0, 0);
    double x_lo = 1e9, x_hi = -1e9; int64_t n = 0;
    for (int i = 0; i < 400000; ++i) {                                          // slow sweep -> +
      t.q = 0.0; t.qd = 0.0; n = static_cast<int64_t>(i * 0.05); t.step(n);
      if (std::fabs(t.st.F_joint) < 1e-9) {x_lo = std::min(x_lo, t.st.th / pb.K); x_hi = std::max(x_hi, t.st.th / pb.K);}
      if (t.st.th / pb.K > 3 * b) {break;}
    }
    // the rotor sweeps from the centre; zero force while |th/K - q| < b  =>  free width reaches +b
    EXPECT_NEAR(x_hi, b, 0.05 * b) << "b " << b;
  }
}

TEST(Stepper, U8_EncoderCounts)
{
  StepperParams p = base_params(); p.cpr = 4096; StepperModel s; s.init(p, 0.0, 0);
  for (double th : {0.0, 0.0001, 0.7, -0.7, 6.28, 12.5, -33.3, 1e5 * 2 * M_PI + 0.3}) {
    s.th = th; EXPECT_EQ(s.counts(), static_cast<int32_t>(std::floor(th * 4096.0 / (2 * M_PI)))) << th;
  }
}

TEST(Stepper, U8b_TransmissionLoss)
{
  for (double eta : {0.64, 0.95}) {
    StepperParams p = base_params(); p.K = eta < 0.7 ? 2.0 * M_PI / 0.008 : 3.0; p.eta = eta; p.zeta = 0.10;
    const double F = eta < 0.7 ? 11.6 : 0.2, v = eta < 0.7 ? 0.005 : 0.2;     // lift gravity 11.6 N at 5 mm/s; belt 0.2 N m at 0.2 rad/s
    for (int dir : {+1, -1}) {                                               // dir +1: moving against the load (drive), -1: with it (back-drive)
      Toy t(p, eta < 0.7 ? 12.0 : 0.05, 0.0); t.Fext = -F;                    // constant load force opposing +q
      const double sp = dir * v; int64_t n = 0; double steps = 0.0, tau_sum = 0.0; int cnt = 0;
      t.qd = sp; t.st.th = p.K * 0.0;
      for (int i = 0; i < 12000; ++i) {
        steps += sp * p.K / p.step_angle() * t.dt; n = static_cast<int64_t>(std::floor(steps)); t.step(n);
        if (i > 8000) {tau_sum += t.st.tau_el * p.K; ++cnt;}
      }
      const double expect = F * (1.0 + (dir > 0 ? 1.0 : -1.0) * p.c_f());
      EXPECT_NEAR(tau_sum / cnt, expect, 0.03 * expect) << "eta " << eta << " dir " << dir;
    }
  }
  // the M8 steering screw (eta 0.30) does not back-drive: driver off, 140 N, 60 s
  StepperParams p = base_params(); p.K = 2.0 * M_PI / 0.00125; p.eta = 0.30; p.T_det = 0.0;
  Toy t(p, 10.0, 0.0); t.Fext = 140.0; t.on = false; const double q0 = t.q;
  for (int i = 0; i < 20000; ++i) {t.step(0);}                                // 10 s then extrapolate to a minute
  const double creep_mm_per_min = std::fabs(t.q - q0) * 1e3 * 6.0;
  EXPECT_LT(creep_mm_per_min, 0.1);
}
