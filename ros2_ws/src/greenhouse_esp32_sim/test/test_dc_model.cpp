// Unit checks U9, U9b of the DC drive model: stall torque, no-load speed, torque-speed line, battery scaling, current lag,
// open-differential split (RULES.md section 3).
#include <gtest/gtest.h>

#include <cmath>

#include "greenhouse_esp32_sim/dc_drive_model.hpp"

using namespace gh_sim;

namespace
{
DcDriveParams params()
{
  DcDriveParams p; p.T_s = 0.2644; p.w0 = 5000.0 * 2 * M_PI / 60.0; p.V_nom = 12.0; p.V_bat = 12.0; p.gear = 60.2 * 2.0; p.eta = 0.73 * 0.85;
  p.L = 1e-3; p.R = 12.0 / 14.0; return p;
}
// two wheels (inertia J each, optional constant opposing torque), carrier = mean
struct Toy
{
  DcDriveModel dc; double J = 0.2, w_r = 0.0, w_l = 0.0, load = 0.0, dt = 5e-4;
  explicit Toy(const DcDriveParams & p) {dc.init(p);}
  void step(double duty, DriveMode m = DriveMode::DRIVE, double vb = -1.0)
  {
    const double Tw = dc.step(dt, duty, m, w_r, w_l, vb);
    w_r += dt * (Tw - load * (w_r > 0 ? 1 : (w_r < 0 ? -1 : 0))) / J; w_l += dt * (Tw - load * (w_l > 0 ? 1 : (w_l < 0 ? -1 : 0))) / J;
  }
};
}  // namespace

TEST(Dc, U9_StallNoLoadAndLine)
{
  const DcDriveParams p = params();
  {   // stall: both wheels locked, duty 1, 12.0 V: total wheel torque = T_s gear eta
    DcDriveModel d; d.init(p); double Tw = 0; for (int i = 0; i < 200; ++i) {Tw = d.step(5e-4, 1.0, DriveMode::DRIVE, 0.0, 0.0);}
    EXPECT_NEAR(2 * Tw, p.T_s * p.gear * p.eta, 0.01 * p.T_s * p.gear * p.eta);
  }
  {   // no load: speed -> w0 / gear
    Toy t(p); for (int i = 0; i < 20000; ++i) {t.step(1.0);}
    EXPECT_NEAR(0.5 * (t.w_r + t.w_l), p.w0 / p.gear, 0.01 * p.w0 / p.gear);
  }
  for (double u : {0.3, 0.5, 0.7, 0.9, 1.0}) {   // line: steady speed under a constant wheel torque L each: T_m = 2L/(gear eta), w_m = w0 (u - T_m/T_s)
    Toy t(p); t.load = 4.0; t.J = 2.0; for (int i = 0; i < 80000; ++i) {t.step(u);}
    const double Tm = 2 * t.load / (p.gear * p.eta), expect = p.w0 * (u - Tm / p.T_s) / p.gear;
    if (expect > 0.2) {EXPECT_NEAR(0.5 * (t.w_r + t.w_l), expect, 0.02 * expect) << "duty " << u;}
  }
  {   // battery 11 V: no-load speed scales with V
    Toy t(p); for (int i = 0; i < 20000; ++i) {t.step(1.0, DriveMode::DRIVE, 11.0);}
    EXPECT_NEAR(0.5 * (t.w_r + t.w_l), p.w0 / p.gear * 11.0 / 12.0, 0.01 * p.w0 / p.gear);
  }
  {   // current lag: first-order with L/R = 1.17 ms
    DcDriveModel d; d.init(p); double T63 = -1; const double Tfinal = p.T_s;
    for (int i = 1; i <= 100 && T63 < 0; ++i) {d.step(5e-5, 1.0, DriveMode::DRIVE, 0.0, 0.0); if (d.T_m >= 0.632 * Tfinal) {T63 = i * 5e-5;}}
    EXPECT_NEAR(T63, p.L / p.R, 0.2 * p.L / p.R);
  }
  {   // brake (terminals shorted) opposes motion; coast is free
    Toy t(p); t.w_r = t.w_l = 3.0; t.step(0.0, DriveMode::BRAKE); EXPECT_LT(t.w_r, 3.0);
    Toy c(p); c.w_r = c.w_l = 3.0; for (int i = 0; i < 100; ++i) {c.step(0.0, DriveMode::COAST);} EXPECT_NEAR(c.w_r, 3.0, 1e-12);
  }
}

TEST(Dc, U9b_OpenDifferential)
{
  const DcDriveParams p = params(); DcDriveModel d; d.init(p);
  // one wheel locked, the other free: the model returns ONE torque applied to BOTH wheels (equal split) and sees the mean speed
  double a = 0, b = 0; for (int i = 0; i < 200; ++i) {a = d.step(5e-4, 0.6, DriveMode::DRIVE, 0.0, 2.0);}
  DcDriveModel d2; d2.init(p); for (int i = 0; i < 200; ++i) {b = d2.step(5e-4, 0.6, DriveMode::DRIVE, 1.0, 1.0);}   // same mean speed
  EXPECT_NEAR(a, b, 1e-9 * std::fabs(a));
  EXPECT_NEAR(d.w_m, p.gear * 1.0, 1e-9);
}
