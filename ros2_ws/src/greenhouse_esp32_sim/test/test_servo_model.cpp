// Unit checks U10, U10b, U10c, U10e of the servo model (RULES.md section 3) on a toy joint (inertia, no gravity unless stated).
#include <gtest/gtest.h>

#include <cmath>

#include "greenhouse_esp32_sim/servo_model.hpp"

using gh_sim::ServoModel;
using gh_sim::ServoParams;

namespace
{
struct Toy
{
  ServoModel sv; double J, q = 0.0, qd = 0.0, Fext = 0.0, dt = 5e-4; double pulse;
  Toy(const ServoParams & p, double inertia) : J(inertia) {sv.init(p); pulse = p.center_us;}
  void step() {const double T = sv.torque(q, qd, pulse) + Fext; qd += dt * T / J; q += dt * qd;}
};
ServoParams mg995() {ServoParams p; p.T_s = 1.18; p.w_nl = 6.545; return p;}
ServoParams ft5835() {ServoParams p; p.T_s = 3.48 * 0.9 / 2; p.w_nl = 5.454; return p;}
}  // namespace

TEST(Servo, U10_SlewIsTheNoLoadSpeed)
{
  for (auto p : {mg995(), ft5835()}) {
    Toy t(p, 1.3e-3); t.pulse = p.center_us + p.us_per_rad * (60.0 * M_PI / 180.0);
    const double target = 60.0 * M_PI / 180.0; double t10 = -1, t80 = -1, vmax = 0.0;
    for (int i = 0; i < 6000; ++i) {
      t.step(); vmax = std::max(vmax, t.qd);
      if (t10 < 0 && t.q >= 0.1 * target) {t10 = i * t.dt;} if (t80 < 0 && t.q >= 0.8 * target) {t80 = i * t.dt;}
    }
    const double slew = 0.7 * target / (t80 - t10);
    EXPECT_NEAR(slew, p.w_nl, 0.10 * p.w_nl) << "T_s " << p.T_s;
    EXPECT_LE(vmax, 1.02 * p.w_nl);
    EXPECT_NEAR(t.q, target, p.us_per_rad > 0 ? t.sv.deadband_rad() * 1.5 : 0) ;
  }
}

TEST(Servo, U10b_StallTorque)
{
  for (auto p : {mg995(), ft5835()}) {
    ServoModel s; s.init(p); const double T = s.torque(0.0, 0.0, p.center_us + p.us_per_rad * (90.0 * M_PI / 180.0));
    EXPECT_NEAR(T, p.T_s, 0.03 * p.T_s);
  }
}

TEST(Servo, U10c_Deadband)
{
  const ServoParams p = mg995();
  for (double d : {0.0, 1.0, 2.0, 3.0, 6.0}) {
    Toy t(p, 1.3e-3); t.pulse = p.center_us + d;
    for (int i = 0; i < 4000; ++i) {t.step();}                                   // 2 s
    const double expect_move = std::max(0.0, d - p.deadband_us) / p.us_per_rad;    // moves until the error is inside the deadband
    if (d <= 2.0) {EXPECT_LT(std::fabs(t.q), 1e-9) << d << " us";}
    else {EXPECT_GT(t.q, 0.5 * expect_move) << d << " us";  EXPECT_NEAR(t.q, expect_move, 0.25 * expect_move + 1e-5);}
  }
}

TEST(Servo, U10e_DroopUnderLoad)
{
  const ServoParams p = mg995(); const double load = 0.10;
  Toy t(p, 1.3e-3); t.Fext = -load; t.pulse = p.center_us;                           // hold 0 against 0.1 N m
  for (int i = 0; i < 20000; ++i) {t.step();}
  const double expect = load * p.e_sat / p.T_s + t.sv.deadband_rad();
  EXPECT_NEAR(-t.q, expect, 0.05 * expect) << "droop " << -t.q << " vs " << expect;
}
