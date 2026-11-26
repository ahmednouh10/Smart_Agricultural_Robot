// Firmware core behaviour through the fake ESP32 on a virtual clock (deterministic): tracking, limits, watchdog,
// step-loss closed loop, E-stop and the steering soft limit. These are the PROTOCOL.md section 5 rules.
#include <gtest/gtest.h>

#include <cmath>
#include <functional>

#include "greenhouse_robot_hardware/fake_esp32.hpp"

using namespace gh_hw;

namespace
{
struct Rig
{
  FakeEsp32 esp{0, true};           // clock offset 0: esp time == virtual host time
  uint64_t t = 1000000;             // virtual host clock [us]
  uint16_t seq = 0;
  StateMsg last{};
  uint8_t buf[kMaxPacket];
  FrameSplitter sp;

  void send(const CommandMsg & c)
  {
    uint8_t f[kMaxFrame]; const size_t n = encode_frame(c, seq++, f); esp.receive(f, n, t);
  }
  void drain()
  {
    uint8_t out[8192]; const size_t n = esp.poll(t, out, sizeof(out));
    sp.feed(out, n, [&](const uint8_t * f, size_t k) {Packet p; StateMsg s; if (decode_frame(f, k, buf, p) && parse(p, s)) {last = s;}});
  }
  // run for `secs` at 100 Hz; ref(axis, time) gives the reference; mode on the first frame
  void run(double secs, const std::function<void(CommandMsg &, double)> & fill, ModeRequest first = ModeRequest::NONE, bool send_cmds = true)
  {
    const int n = static_cast<int>(secs * 100);
    for (int k = 0; k < n; ++k) {
      if (send_cmds) {
        CommandMsg c; c.host_time_us = t; c.t_exec_us = t + static_cast<uint64_t>(kLeadTime * 1e6);
        c.mode = k == 0 ? first : ModeRequest::NONE;
        for (auto & a : c.axis) {a.cmd = AxisCmd::TRACK;}
        fill(c, (c.t_exec_us) * 1e-6);
        send(c);
      }
      t += 10000; drain();
    }
  }
};
void hold_all(CommandMsg & c, double) {for (auto & a : c.axis) {a.cmd = AxisCmd::TRACK; a.ref = 0; a.ref_dot = 0;}}
}  // namespace

TEST(FirmwareCore, TracksASmoothReferenceWithTheLeadDelay)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  ASSERT_TRUE(r.last.status & ST_ENABLED);
  const double A = 0.4, w = 2.0;                     // 0.8 rad/s, 1.6 rad/s^2: inside the shoulder planning limits
  const double t0 = r.t * 1e-6 + kLeadTime;
  double worst = 0.0;
  r.run(3.0, [&](CommandMsg & c, double te) {
    for (auto & a : c.axis) {a.ref = 0; a.ref_dot = 0;}
    const double tt = std::max(0.0, te - t0);
    c.axis[SHOULDER].ref = static_cast<float>(A * (1 - std::cos(w * tt))); c.axis[SHOULDER].ref_dot = static_cast<float>(A * w * std::sin(w * tt));
  });
  // compare the executed position with the reference at the time it applies (now)
  const double tn = r.last.esp_time_us * 1e-6, tt = std::max(0.0, tn - t0);   // time of the last STATE frame
  worst = std::fabs(r.last.axis[SHOULDER].pos - A * (1 - std::cos(w * tt)));
  EXPECT_LT(worst, 2e-3);                               // encoder quantisation 0.5 mrad + interpolation
  EXPECT_EQ(r.last.clamp_count, 0) << "the firmware clamp must not act on a reference inside the planning limits";
  EXPECT_FALSE(r.last.status & ST_QUEUE_UNDERRUN);
}

TEST(FirmwareCore, ClampsAStepAndCountsIt)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  r.run(2.0, [&](CommandMsg & c, double) {hold_all(c, 0); c.axis[ELBOW].ref = 1.0f;});   // 1 rad step
  EXPECT_GT(r.last.clamp_count, 0);
  EXPECT_NEAR(r.last.axis[ELBOW].pos, 1.0, 2e-3);      // arrives
  EXPECT_LE(std::fabs(r.esp.core().axis(ELBOW).lim.v), kAxes[ELBOW].v_max + 1e-9);
}

TEST(FirmwareCore, WatchdogDeceleratesToHold)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  r.run(1.0, [&](CommandMsg & c, double) {hold_all(c, 0); c.axis[DRIVE].ref_dot = 2.0f; c.axis[DRIVE].ref = static_cast<float>(2.0 * (r.t * 1e-6));});
  r.run(2.0, hold_all, ModeRequest::NONE, false);      // link silent for 2 s (braking from 4.8 rad/s at 4.3 rad/s^2 takes ~1.1 s)
  EXPECT_TRUE(r.last.status & ST_WATCHDOG);
  EXPECT_NEAR(r.last.axis[DRIVE].vel, 0.0, 1e-9);
}

TEST(FirmwareCore, StepLossIsCorrectedThenFaults)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  r.esp.inject_slip(SHOULDER, -4.0);                   // rotor slips one electrical cycle backwards
  r.run(0.5, hold_all);
  const double full_step = 1.0 / (kAxes[SHOULDER].steps_per_unit / kAxes[SHOULDER].microsteps);
  EXPECT_NEAR(r.last.axis[SHOULDER].pos, 0.0, 1.0 * full_step) << "closed loop re-issued the lost steps";
  EXPECT_FALSE(r.last.status & ST_FAULT);
  r.esp.inject_slip(SHOULDER, -20.0);                  // beyond the fault threshold
  r.run(0.3, hold_all);
  EXPECT_TRUE(r.last.status & ST_FAULT);
  EXPECT_EQ(r.last.fault_code, F_STEP_LOSS_SHOULDER);
  EXPECT_FALSE(r.last.status & ST_POS_VALID_ARM);
}

TEST(FirmwareCore, EstopKeepsLiftAndEncodersButNotTheSteering)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  r.esp.set_estop(true); r.run(0.1, hold_all);
  EXPECT_TRUE(r.last.status & ST_ESTOP);
  EXPECT_FALSE(r.last.status & ST_ENABLED);
  EXPECT_TRUE(r.last.status & ST_POS_VALID_ARM) << "encoders (and the lift's holding current) keep the arm position known";
  EXPECT_FALSE(r.last.status & ST_POS_VALID_STEER) << "the de-energised nut has no encoder";
  r.esp.set_estop(false); r.run(0.1, hold_all);
  EXPECT_FALSE(r.last.status & ST_ENABLED) << "never re-enabled automatically after an E-stop";
}

TEST(FirmwareCore, SteeringNutStaysInsideTheSoftLimit)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  r.run(2.0, [&](CommandMsg & c, double) {hold_all(c, 0); c.axis[STEER_NUT].ref = -0.020f;});   // 20 mm right: past it
  EXPECT_GE(r.last.axis[STEER_NUT].pos, kAxes[STEER_NUT].lower - 1e-6);
  EXPECT_NEAR(r.last.axis[STEER_NUT].pos, kAxes[STEER_NUT].lower, 1e-4);
}
