// Firmware core behaviour through the fake ESP32 on a virtual clock (deterministic): tracking, limits, watchdog,
// step-loss closed loop, E-stop and the steering soft limit. These are the PROTOCOL.md section 5 rules.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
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
  // the steering-angle encoders (student 2026-12-18, RULES steering_encoders SE2) keep the steering known through an E-stop; without them it is lost
  EXPECT_EQ((r.last.status & ST_POS_VALID_STEER) != 0, kHasKingpinEncoders) << "steering position after an E-stop";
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

// Step 3 (2026-11-26): a blocked rotor is re-based (no step burst) and recovers through the limiter, without a fault.
// The elbow (+-2.5 rad, same planning limits as the shoulder) is first moved to -1.5 rad so that 1 rad/s stays inside its range.
TEST(FirmwareCore, BlockedRotorIsRebasedAndRecoversThroughTheLimiter)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  const double t_a = r.t * 1e-6 + 0.1, v = 1.0, q_a = -1.5;                       // phase A: smooth move 0 -> -1.5 rad over 4 s (<= 0.6 rad/s)
  auto smooth = [&](double x) {const double u = std::min(1.0, std::max(0.0, x / 4.0)); return q_a * (3 * u * u - 2 * u * u * u);};
  auto smooth_d = [&](double x) {const double u = std::min(1.0, std::max(0.0, x / 4.0)); return x < 0 || x > 4.0 ? 0.0 : q_a * (6 * u - 6 * u * u) / 4.0;};
  r.run(4.5, [&](CommandMsg & c, double te) {
    for (auto & a : c.axis) {a.cmd = AxisCmd::TRACK; a.ref = 0; a.ref_dot = 0;}
    c.axis[ELBOW].ref = static_cast<float>(smooth(te - t_a)); c.axis[ELBOW].ref_dot = static_cast<float>(smooth_d(te - t_a));
  });
  const double t0 = r.t * 1e-6 + 0.2;                                              // phase B: 1 rad/s after a 0.5 s smooth start
  auto refB = [&](double x) {x = std::max(0.0, x); return q_a + (x < 0.5 ? v * x * x : v * (x - 0.25));};
  auto ramp = [&](CommandMsg & c, double te) {
    for (auto & a : c.axis) {a.cmd = AxisCmd::TRACK; a.ref = 0; a.ref_dot = 0;}
    const double x = std::max(0.0, te - t0);
    c.axis[ELBOW].ref = static_cast<float>(refB(x)); c.axis[ELBOW].ref_dot = static_cast<float>(x < 0.5 ? 2 * v * x : v);
  };
  r.run(1.2, ramp);
  const double full_step = 1.0 / (kAxes[ELBOW].steps_per_unit / kAxes[ELBOW].microsteps);
  auto ref_now = [&]() {return refB(r.t * 1e-6 - t0);};      // the reference being EXECUTED now (stamped one lead time ago)
  EXPECT_NEAR(r.last.axis[ELBOW].pos, ref_now(), 1.5 * full_step) << "tracking before the block";
  r.esp.block(ELBOW, true);
  r.run(0.3, ramp);                                                                // rotor frozen for 300 ms while the reference moves on
  EXPECT_FALSE(r.last.status & ST_FAULT) << "a blocked rotor for 300 ms is re-based, not a fault";
  EXPECT_GT(r.esp.core().resync_count(), 0) << "the slip was detected";
  r.esp.block(ELBOW, false);
  const double gap0 = ref_now() - r.last.axis[ELBOW].pos;
  double t_rec = -1.0;
  for (int k = 0; k < 300; ++k) {
    r.run(0.01, ramp);
    if (std::getenv("GH_DEBUG") && k % 10 == 0) {std::printf("k %d pos %.4f ref %.4f lim.v %.3f resync %d fault %d\n", k, r.last.axis[ELBOW].pos, ref_now(), r.esp.core().axis(ELBOW).lim.v, r.esp.core().resync_count(), r.last.fault_code);}
    if (t_rec < 0 && std::fabs(r.last.axis[ELBOW].pos - ref_now()) <= 1.5 * full_step) {t_rec = (k + 1) * 0.01;}
  }
  EXPECT_FALSE(r.last.status & ST_FAULT);
  ASSERT_GT(t_rec, 0.0) << "never recovered to the reference";
  const double bound = gap0 / (kAxes[ELBOW].v_max - v) + 2.0 * kAxes[ELBOW].v_max / kAxes[ELBOW].a_max;   // close the gap at the limiter's speed margin + accel/decel
  EXPECT_LE(t_rec, bound) << "recovery time " << t_rec << " s, gap at release " << gap0 << " rad";
  EXPECT_NEAR(r.last.axis[ELBOW].pos, ref_now(), 2 * full_step) << "on the reference at the end";
}

// ---- two boards and the wrist encoder (sim_results/two_esp32/RULES.md, 2026-12-15) --------------------------------------------------
namespace
{
constexpr double kDeg = M_PI / 180.0;
const double kWristCount = 1.0 / kAxes[WRIST_PITCH].counts_per_unit;
void wrist_to(CommandMsg & c, double q) {hold_all(c, 0); c.axis[WRIST_PITCH].ref = static_cast<float>(q);}
}  // namespace

TEST(TwoBoards, B1_EachBoardRunsOnlyItsOwnAxes)
{
  if (kNumBoards < 2) {GTEST_SKIP() << "one ESP32 since 2026-12-18";}
  constexpr uint8_t BOARD_ARM = 0, BOARD_BASE = 1;
  for (uint8_t b : {BOARD_ARM, BOARD_BASE}) {
    Rig r; r.esp = FakeEsp32(0, true, b); r.run(0.2, hold_all, ModeRequest::ENABLE);
    ASSERT_TRUE(r.last.status & ST_ENABLED); EXPECT_EQ(r.last.board, b);
    const double target[kNumAxes] = {0.02, 0.2, 0.2, 0.005, 0.2, 0.1, 0.5};
    r.run(3.0, [&](CommandMsg & c, double) {hold_all(c, 0); for (int i = 0; i < kNumAxes; ++i) {c.axis[i].ref = static_cast<float>(target[i]);}});
    for (int i = 0; i < kNumAxes; ++i) {
      if (kAxisBoard[i] == b) {EXPECT_NEAR(r.last.axis[i].pos, target[i], 4e-3) << kAxes[i].name << " on its board";}
      else {
        EXPECT_EQ(r.last.axis[i].pos, 0.f) << kAxes[i].name << " reported by the other board"; EXPECT_EQ(r.last.axis[i].steps, 0);
        EXPECT_EQ(r.esp.core().axis(i).lim.p, 0.0) << kAxes[i].name << " must not move on the other board";
      }
    }
    EXPECT_EQ((r.last.status & ST_POS_VALID_ARM) != 0, b == BOARD_ARM); EXPECT_EQ((r.last.status & ST_POS_VALID_STEER) != 0, b == BOARD_BASE);
    r.run(0.1, hold_all, b == BOARD_ARM ? ModeRequest::HOME_STEER : ModeRequest::HOME_ARM);
    EXPECT_FALSE(r.last.status & ST_HOMING) << "the other board's homing request is ignored";
  }
}

TEST(WristEncoder, B6_ReportsThePlantAndTheTrimRemovesTheSag)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  r.run(1.5, [](CommandMsg & c, double) {wrist_to(c, 0.5);});
  r.esp.set_servo_sag(WRIST_PITCH, 0.8 * kDeg);                       // the load appears
  r.run(0.02, [](CommandMsg & c, double) {wrist_to(c, 0.5);});
  EXPECT_LT(r.last.axis[WRIST_PITCH].pos, 0.5 - 0.6 * kDeg) << "the sag is visible to the Pi";
  const double plant = r.esp.core().axis(WRIST_PITCH).servo_target() - 0.8 * kDeg;
  EXPECT_NEAR(r.last.axis[WRIST_PITCH].pos, plant, 1.5 * kWristCount);   // 1 count + one STATE period of trim motion
  r.run(0.5, [](CommandMsg & c, double) {wrist_to(c, 0.5);});
  EXPECT_NEAR(r.last.axis[WRIST_PITCH].pos, 0.5, kServoTrim.band + kWristCount) << "the trim removed it";
  EXPECT_EQ(r.last.fault_code, F_NONE);
}

TEST(WristEncoder, B9_NoCreepWhileDisabledAndNoJumpAfterAnEstop)
{
  Rig r; r.esp.set_servo_sag(WRIST_PITCH, 0.8 * kDeg); r.run(0.2, hold_all, ModeRequest::ENABLE);
  r.run(2.0, [](CommandMsg & c, double) {wrist_to(c, 0.5);});
  auto hold = [](CommandMsg & c, double) {wrist_to(c, 0.5);};
  const double q0 = r.last.axis[WRIST_PITCH].pos;
  r.run(10.0, hold, ModeRequest::HOLD);
  EXPECT_FALSE(r.last.status & ST_ENABLED); EXPECT_NEAR(r.last.axis[WRIST_PITCH].pos, q0, 0.1 * kDeg) << "10 s disabled";
  r.run(0.1, hold, ModeRequest::ENABLE); r.esp.set_estop(true); r.run(2.0, hold); r.esp.set_estop(false); r.run(8.0, hold);
  EXPECT_NEAR(r.last.axis[WRIST_PITCH].pos, q0, 0.1 * kDeg) << "through an E-stop";
  // moved by hand by 20 deg while stopped: the command follows the joint, so enabling does not snap it back at full speed
  const double q1 = q0 - 20.0 * kDeg; const AxisCore & a = r.esp.core().axis(WRIST_PITCH);
  r.esp.set_estop(true); r.esp.place(WRIST_PITCH, q1); r.run(0.1, hold);
  EXPECT_NEAR(a.lim.p, q1, kWristCount) << "the plan restarted from the encoder";
  r.esp.block(WRIST_PITCH, false); r.esp.set_estop(false); r.run(1.0, hold);
  EXPECT_NEAR(r.last.axis[WRIST_PITCH].pos, q1, 1.0 * kDeg) << "released: it stays there until ENABLE";
  r.run(0.01, hold, ModeRequest::ENABLE); double v = 0.0;
  for (int k = 0; k < 100; ++k) {r.run(0.01, hold); v = std::max(v, std::fabs(a.lim.v));}
  EXPECT_LE(v, kAxes[WRIST_PITCH].v_max + 1e-9); EXPECT_EQ(r.last.fault_code, F_NONE);
  EXPECT_NEAR(r.last.axis[WRIST_PITCH].pos, 0.5, kServoTrim.band + kWristCount) << "ENABLE brings it back through the limiter";
}

TEST(WristEncoder, B10_BlockedWristFaultsAndAFastMoveDoesNot)
{
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  // a full swing at the planning limits, with the servo lag of the honest model (about 0.08 rad) as a standing error
  r.esp.set_servo_sag(WRIST_PITCH, 0.08); r.run(2.0, [](CommandMsg & c, double) {wrist_to(c, 1.2);});
  EXPECT_EQ(r.last.fault_code, F_NONE);
  r.esp.set_servo_sag(WRIST_PITCH, 0.0); r.run(0.5, [](CommandMsg & c, double) {wrist_to(c, 1.2);});
  r.esp.block(WRIST_PITCH, true); r.run(1.5, [](CommandMsg & c, double) {wrist_to(c, 0.0);});
  EXPECT_TRUE(r.last.status & ST_FAULT); EXPECT_EQ(r.last.fault_code, F_SERVO_TRACKING);
  EXPECT_NEAR(r.esp.core().axis(WRIST_PITCH).servo_target(), r.last.axis[WRIST_PITCH].pos, 1e-3) << "it stops pushing against the block";
}

// Student 2026-12-16: the servos hold their position in an E-stop (wrist and shear; not "the shear opens").
TEST(FirmwareCore, EstopServosHoldTheirLastPulse)
{
  Rig r; auto closed = [](CommandMsg & c, double) {hold_all(c, 0); c.axis[WRIST_PITCH].ref = 0.3f; c.axis[SHEAR].ref = 0.10f;};
  r.run(0.2, closed, ModeRequest::ENABLE); r.run(3.0, closed);
  const double w = r.esp.core().servo_pwm_us(WRIST_PITCH), s = r.esp.core().servo_pwm_us(SHEAR);
  ASSERT_GT(std::fabs(w - kAxes[WRIST_PITCH].pwm_center_us), 100.0) << "the test must hold away from the centre"; ASSERT_GT(std::fabs(s - kAxes[SHEAR].pwm_center_us), 10.0);
  r.esp.set_estop(true); r.run(2.0, hold_all);                         // the Pi asks for another position meanwhile: ignored
  EXPECT_NEAR(r.esp.core().servo_pwm_us(WRIST_PITCH), w, 1.0); EXPECT_NEAR(r.esp.core().servo_pwm_us(SHEAR), s, 1.0);
}


// ---- steering-angle encoders on the front wheels (student 2026-12-18; sim_results/steering_encoders/RULES.md) ----------------------------------
TEST(SteeringEncoders, SE2_SteeringIsValidAtPowerUpWithoutHoming)
{
  if (!kHasKingpinEncoders) {GTEST_SKIP() << "no kingpin encoders in motors.yaml";}
  Rig r; r.esp = FakeEsp32(0, false);                       // nothing homed
  r.run(0.1, hold_all);
  EXPECT_TRUE(r.last.status & ST_POS_VALID_STEER) << "absolute encoders: no HOME_STEER needed";
  EXPECT_FALSE(r.last.status & ST_POS_VALID_ARM) << "the arm still needs its homing";
  EXPECT_TRUE(r.last.status & ST_KINGPIN_OK); EXPECT_FALSE(r.last.status & ST_FAULT);
}

TEST(SteeringEncoders, SE3_MissedNutStepsAreRebasedOnTheEncoders)
{
  if (!kHasKingpinEncoders) {GTEST_SKIP() << "no kingpin encoders in motors.yaml";}
  Rig r; r.run(0.2, hold_all, ModeRequest::ENABLE);
  const double lost = 0.5 * (kNutResyncBandFullSteps + kNutStepLossFaultFullSteps);   // between the re-base band and the fault limit (amendments 1, 2)
  r.esp.inject_slip(STEER_NUT, -lost);
  r.run(0.05, hold_all);
  const double full_step = 1.0 / (kAxes[STEER_NUT].steps_per_unit / kAxes[STEER_NUT].microsteps);
  r.run(0.5, hold_all);
  EXPECT_NEAR(r.last.axis[STEER_NUT].pos, 0.0, 7.0 * full_step) << "the steering is back on its plan (the reported nut is the encoder reading: 1 count = up to 6.5 full steps)";
  EXPECT_LT(std::fabs(r.last.axis[STEER_NUT].pos), 0.5 * lost * full_step) << "most of the lost steps were corrected";
  EXPECT_FALSE(r.last.status & ST_FAULT);
}

TEST(SteeringEncoders, SE4_MismatchOrSilentEncoderIsAFault)
{
  if (!kHasKingpinEncoders) {GTEST_SKIP() << "no kingpin encoders in motors.yaml";}
  Rig a; a.run(0.2, hold_all, ModeRequest::ENABLE);
  a.esp.kingpin_offset(1, 0.5 * kKingpinMismatch); a.run(0.3, hold_all);
  EXPECT_FALSE(a.last.status & ST_FAULT) << "half the limit is tolerated";
  a.esp.kingpin_offset(1, 2.0 * kKingpinMismatch); a.run(0.3, hold_all);
  EXPECT_TRUE(a.last.status & ST_FAULT); EXPECT_EQ(a.last.fault_code, F_STEER_MISMATCH);
  Rig b; b.run(0.2, hold_all, ModeRequest::ENABLE);
  b.esp.kingpins_answer(false); b.run(0.1, hold_all);
  EXPECT_TRUE(b.last.status & ST_FAULT); EXPECT_EQ(b.last.fault_code, F_STEER_ENCODER_LOST); EXPECT_FALSE(b.last.status & ST_KINGPIN_OK);
}

// ---- review bugs 1 and 2 (2026-12-22) -----------------------------------------------------------------------------------------------------------
// A step-loss fault must not move the emitted step target: a jump there is a burst of steps in one tick, just when the joint has already slipped.
namespace
{
struct Bench                                                 // the core alone, 1 kHz ticks, encoder set by hand
{
  FirmwareCore c; uint64_t t = 1000000;
  Bench() {const double h[3] = {0.1, 0.0, 0.0}; c.homed_arm(h); tick(5);}
  void mode(ModeRequest m) {CommandMsg q; q.mode = m; q.host_time_us = t; q.t_exec_us = t + 30000; for (auto & x : q.axis) {x.cmd = AxisCmd::HOLD;} c.on_command(q, t);}
  void tick(int n = 1) {for (int i = 0; i < n; ++i) {c.set_kingpins(FirmwareCore::kingpin_counts(0, right_from_nut(0.0)), FirmwareCore::kingpin_counts(1, left_from_nut(0.0)), true, t); c.tick(t, 1e-3); t += 1000;}}
  void shoulder_at(double full_steps) {const auto & a = kAxes[SHOULDER]; c.set_encoder(SHOULDER, static_cast<int32_t>(std::lround(full_steps * a.microsteps / a.steps_per_unit * a.counts_per_unit)));}
};
}  // namespace

TEST(FirmwareCore, StepLossFaultEmitsNoStepBurst)
{
  for (int slips : {0, 3}) {                                 // without and with earlier re-bases (a standing offset)
    Bench b; b.mode(ModeRequest::ENABLE); b.tick(5); double pos = 0.0; const AxisCore & a = b.c.axis(SHOULDER);
    for (int k = 0; k < slips; ++k) {pos -= 4.0; b.shoulder_at(pos); for (int i = 0; i < 4; ++i) {b.mode(ModeRequest::NONE); b.tick(100);}}
    ASSERT_FALSE(b.c.fault()); const int32_t before = a.step_target();
    b.shoulder_at(pos - 20.0); b.tick();
    ASSERT_EQ(b.c.fault_code(), F_STEP_LOSS_SHOULDER);
    EXPECT_EQ(a.step_target(), before) << slips << " earlier slips: steps emitted in the tick of the fault";
    b.tick(200); EXPECT_NEAR(a.step_target(), before, 1) << "and none afterwards";
    EXPECT_NEAR(a.lim.p, a.encoder_pos(), 1e-9) << "the joint holds where the encoder says";
  }
}

TEST(FirmwareCore, TooManyRebasesFaultEmitsNoStepBurst)
{
  // each re-base brakes from the measured speed, which emits a few steps: the limit is what the axis can do at full speed in one tick
  Bench b; b.mode(ModeRequest::ENABLE); b.tick(5); const AxisCore & a = b.c.axis(SHOULDER); double pos = 0.0; int worst = 0, at_fault = 0;
  for (int k = 0; k < 10 && !b.c.fault(); ++k) {
    pos -= 4.0; b.shoulder_at(pos); b.mode(ModeRequest::NONE);
    for (int i = 0; i < 20; ++i) {
      const bool was = b.c.fault(); const int32_t t0 = a.step_target(); b.tick(); const int d = std::abs(a.step_target() - t0);
      worst = std::max(worst, d); if (!was && b.c.fault()) {at_fault = d;}
    }
  }
  ASSERT_EQ(b.c.fault_code(), F_STEP_LOSS_SHOULDER);
  EXPECT_LE(worst, static_cast<int>(std::ceil(kAxes[SHOULDER].v_max * 1e-3 * kAxes[SHOULDER].steps_per_unit)) + 1); EXPECT_LE(at_fault, 1) << "steps in the tick of the fault";
}

TEST(FirmwareCore, EstopHoldAndFaultCancelAHomingRequest)
{
  for (const ModeRequest home : {ModeRequest::HOME_ARM, ModeRequest::HOME_STEER}) {
    auto homing = [](const Bench & b) {return b.c.homing_arm() || b.c.homing_steer() || (b.c.state(b.t).status & ST_HOMING);};
    Bench e; e.mode(home); e.tick(); ASSERT_TRUE(homing(e)) << "positive control";
    e.c.set_estop(true); e.tick(); EXPECT_FALSE(homing(e)) << "during the E-stop";
    e.mode(home); e.tick(); EXPECT_FALSE(homing(e)) << "refused while pressed";
    e.c.set_estop(false); e.tick(100); EXPECT_FALSE(homing(e)) << "released: nothing starts by itself";
    Bench h; h.mode(home); h.tick(); ASSERT_TRUE(homing(h)); h.mode(ModeRequest::HOLD); h.tick(); EXPECT_FALSE(homing(h)) << "HOLD";
    Bench f; f.mode(ModeRequest::ENABLE); f.tick(5); f.mode(home); f.tick(); ASSERT_TRUE(homing(f));
    f.shoulder_at(-20.0); f.tick(2); ASSERT_TRUE(f.c.fault()); EXPECT_FALSE(homing(f)) << "a fault";
    f.mode(home); f.tick(); EXPECT_FALSE(homing(f)) << "refused during a fault";
    f.mode(ModeRequest::CLEAR_FAULT); f.tick(100); EXPECT_FALSE(homing(f)) << "cleared: nothing starts by itself";
  }
}

// The simulated boards show homing = true for a while, as the real routine will: the mission accepts a homing only when it saw one (review bug 5).
TEST(FakeEsp32, HomingTakesTimeAndAnEstopEndsIt)
{
  Rig r; r.esp = FakeEsp32(0, false); r.run(0.1, hold_all, ModeRequest::ENABLE); ASSERT_FALSE(r.last.status & ST_POS_VALID_ARM);
  r.run(0.1, hold_all, ModeRequest::HOME_ARM); EXPECT_TRUE(r.last.status & ST_HOMING); EXPECT_FALSE(r.last.status & ST_POS_VALID_ARM);
  r.run(0.5, hold_all); EXPECT_FALSE(r.last.status & ST_HOMING); EXPECT_TRUE(r.last.status & ST_POS_VALID_ARM);
  Rig s; s.esp = FakeEsp32(0, false); s.run(0.1, hold_all, ModeRequest::ENABLE); s.run(0.1, hold_all, ModeRequest::HOME_ARM);
  s.esp.set_estop(true); s.run(0.1, hold_all); s.esp.set_estop(false); s.run(1.0, hold_all);
  EXPECT_FALSE(s.last.status & ST_HOMING); EXPECT_FALSE(s.last.status & ST_POS_VALID_ARM) << "an interrupted homing gives no position";
}

// ---- battery (review recommendation 7, 2026-12-22): a voltage nobody measured must not look like a full battery --------------------
TEST(Battery, IsNotANumberUntilSomethingMeasuredIt)
{
  FirmwareCore core; EXPECT_TRUE(std::isnan(core.state(0).battery_v)) << core.state(0).battery_v;
  core.set_battery(11.4); EXPECT_NEAR(core.state(0).battery_v, 11.4, 1e-5);
  core.set_battery(std::nan("")); EXPECT_TRUE(std::isnan(core.state(0).battery_v)) << "a sensor that fails later is \"not measured\" again";
}

TEST(Battery, TheDriveRunsAsAtNominalVoltageWithoutAMeasurement)
{
  auto duty = [](double v) {DriveLoop d; d.reset(0, 0); double u = 0.0; for (int k = 0; k < 50; ++k) {d.sample(0, 0, 1e-3); u = d.update(true, DriveLoop::Mode::BRAKE, 0.001 * k, 1.0, 1e-3, v);} return u;};
  EXPECT_TRUE(std::isfinite(duty(std::nan("")))); EXPECT_EQ(duty(std::nan("")), duty(kDriveLoop.v_nominal)); EXPECT_NE(duty(9.0), duty(kDriveLoop.v_nominal));
}

TEST(Battery, TheFakeBoardMeasuresItsBattery)
{
  Rig r; r.run(0.1, hold_all); EXPECT_NEAR(r.last.battery_v, 12.6, 1e-5); EXPECT_NEAR(r.esp.core().state(0).battery_v, 12.6, 1e-5) << "through the core, as the real board does";
}
