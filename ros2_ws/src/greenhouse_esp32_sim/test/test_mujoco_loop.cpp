// Firmware in the loop against MuJoCo physics (RULES.md section 3a): F1 slip correction, F3 overload positive control, F4 E-stop,
// F5 watchdog, F6 servo path, plus a drive check on flat ground. Usage: test_mujoco_loop <robot.xml> <motors.yaml>
// (scripts/mujoco_tests.py generates the firmware-actuation MJCF). Virtual host clock; exit code 0 = all PASS.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>

#include "greenhouse_esp32_sim/mujoco_esp32.hpp"

using namespace gh_hw;
using gh_sim::MujocoEsp32;

namespace
{
int g_fail = 0;
void check(bool ok, const char * what, const char * detail = "")
{
  std::printf("  [%s] %s %s\n", ok ? "PASS" : "FAIL", what, detail); if (!ok) {++g_fail;}
}
struct Rig
{
  mjModel * m; std::unique_ptr<MujocoEsp32> esp; uint64_t t = 1000000; uint16_t seq = 0; StateMsg last{}; FrameSplitter sp; uint8_t pk[kMaxPacket];
  std::function<void(int, double, double &, double &)> ref;
  bool send_cmds = true; ModeRequest next_mode = ModeRequest::NONE;
  Rig(const char * xml, const char * motors, const char * keyframe = "home")
  {
    char err[500] = ""; m = mj_loadXML(xml, nullptr, err, sizeof(err)); if (!m) {std::printf("cannot load: %s\n", err); std::exit(2);}
    MujocoEsp32::Options o; o.keyframe = keyframe; o.clock_offset_us = 0;
    esp = std::make_unique<MujocoEsp32>(m, gh_sim::Params::from_file(motors), o);
    ref = [](int, double, double & p, double & v) {p = 0; v = 0;};
  }
  ~Rig() {esp.reset(); mj_deleteModel(m);}
  void run(double secs, std::function<void(double)> every_ms = nullptr)
  {
    const int n = static_cast<int>(secs * 1000);
    for (int ms = 0; ms < n; ++ms) {
      if (ms % 10 == 0 && send_cmds) {
        CommandMsg c; c.host_time_us = t; c.t_exec_us = t + static_cast<uint64_t>(kLeadTime * 1e6); c.mode = next_mode; next_mode = ModeRequest::NONE;
        for (int i = 0; i < kNumAxes; ++i) {double p = 0, v = 0; ref(i, c.t_exec_us * 1e-6, p, v); c.axis[i].cmd = AxisCmd::TRACK; c.axis[i].ref = static_cast<float>(p); c.axis[i].ref_dot = static_cast<float>(v);}
        uint8_t f[kMaxFrame]; const size_t k = encode_frame(c, seq++, f); esp->receive(f, k, t);
      }
      t += 1000; if (every_ms) {every_ms(ms * 1e-3);}
      uint8_t out[16384]; const size_t k = esp->poll(t, out, sizeof(out));
      sp.feed(out, k, [&](const uint8_t * f, size_t kk) {Packet p; StateMsg s; if (decode_frame(f, kk, pk, p) && parse(p, s)) {last = s;}});
    }
  }
  double now() const {return t * 1e-6;}
};
// reference holding the current truth pose for lift, shoulder, elbow, pitch (so enabling does not move anything)
void hold_pose(Rig & r)
{
  const double q[4] = {r.esp->q_true(LIFT), r.esp->q_true(SHOULDER), r.esp->q_true(ELBOW), r.esp->q_true(WRIST_PITCH)};
  r.ref = [q](int i, double, double & p, double & v) {v = 0; p = i == LIFT ? q[0] : i == SHOULDER ? q[1] : i == ELBOW ? q[2] : i == WRIST_PITCH ? q[3] : 0.0;};
}

// shoulder at 1 rad/s sinusoid-free ramp: pos = q0 + 1.0 * x after a 0.5 s smooth start
void shoulder_ramp(Rig & r, double t0, double q0)
{
  const double qe[3] = {r.esp->q_true(LIFT), r.esp->q_true(ELBOW), r.esp->q_true(WRIST_PITCH)};
  r.ref = [=](int i, double te, double & p, double & v) {
    v = 0; p = i == LIFT ? qe[0] : i == ELBOW ? qe[1] : i == WRIST_PITCH ? qe[2] : 0.0;
    if (i == SHOULDER) {const double x = std::max(0.0, te - t0); if (x < 0.5) {p = q0 + x * x; v = 2 * x;} else {p = q0 + x - 0.25; v = 1.0;}}
  };
}

// blocked-rotor slip: the shoulder is held by a stiff external spring-damper for hold_ms while it moves at 1 rad/s, then released
// (the same mechanism as unit check U4, now with the firmware loop and the real arm inertia)
struct SlipRun {long truth_cycles; int resync; int fault; double err_full_after; bool ok;};
SlipRun slip_block(const char * xml, const char * motors, double hold_ms)
{
  Rig r(xml, motors); hold_pose(r); r.next_mode = ModeRequest::ENABLE; r.run(0.5);
  const double q0 = r.esp->q_true(SHOULDER); shoulder_ramp(r, r.now() + 0.1, q0); r.run(1.0);
  const int resync0 = r.esp->core().resync_count(); const double qb = r.esp->q_true(SHOULDER);
  r.run(hold_ms * 1e-3, [&](double) {r.esp->inject_force(SHOULDER, -800.0 * (r.esp->q_true(SHOULDER) - qb) - 10.0 * r.esp->qd_true(SHOULDER));});
  r.esp->inject_force(SHOULDER, 0.0);
  if (std::getenv("GH_TRACE") && hold_ms < 50) {
    r.run(0.4, [&](double tt) {static int c = 0; if ((c++ % 8) == 0) {const auto & st = r.esp->stepper(SHOULDER); std::printf("    t %.3f q %.4f qd %.3f lim.p %.4f lag_el_cycles %.2f rotor-joint %.5f resync %d\n", tt, r.esp->q_true(SHOULDER), r.esp->qd_true(SHOULDER), r.esp->core().axis(SHOULDER).lim.p, (st.th_ref() - st.th) * st.p.N_r / (2 * M_PI), st.th / 3.0 - r.esp->q_true(SHOULDER), r.esp->core().resync_count());}});
  }
  r.run(0.3);                                                              // keep moving after the release: the plan continues
  const double q_end = r.esp->q_true(SHOULDER);
  hold_pose(r); r.run(2.0);
  SlipRun s; s.truth_cycles = r.esp->stats().max_slip_cycles[SHOULDER];
  s.resync = r.esp->core().resync_count() - resync0; s.fault = r.esp->core().fault_code();
  const double q_true = r.esp->q_true(SHOULDER), cmd = r.esp->core().axis(SHOULDER).lim.p; if (std::getenv("GH_DEBUG")) {std::printf("    q0 %.3f qb %.3f q_end %.3f final q %.3f cmd %.3f maxslip %ld\n", q0, qb, q_end, q_true, cmd, r.esp->stats().max_slip_cycles[SHOULDER]);}
  s.err_full_after = std::fabs(q_true - cmd) / (2 * M_PI / 200 / 3.0); s.ok = true;
  return s;
}
// F7 (RULES A11): the steering nut through MuJoCo while the robot rolls. smooth = trapezoids inside the firmware clamps; otherwise position
// steps, as the ackermann controller sends them (the firmware limiter shapes them)
struct NutRun {double load = 0, err = 0, ratio = 0, reach = 0, kp_err = 0; long slips = 0; int fault = 0; bool diverged = false;};
NutRun nut_profile(const char * xml, const char * motors, bool smooth)
{
  Rig r(xml, motors); hold_pose(r); const auto base = r.ref; r.next_mode = ModeRequest::ENABLE; r.run(0.5);
  const double t0 = r.now() + 0.1; const double wp[5] = {0, -4.67e-3, 4.5e-3, -12.5e-3, 0}, vm = 8e-3, am = 0.5;
  r.ref = [=](int i, double te, double & p, double & v) {
    const double x = std::max(0.0, te - t0);
    if (i == DRIVE) {const double w = 0.2 / 0.103, ta = 0.8; v = x < ta ? w * x / ta : w; p = x < ta ? 0.5 * w * x * x / ta : w * (x - ta / 2); return;}
    if (i != STEER_NUT) {base(i, te, p, v); return;}
    p = 0; v = 0;
    for (int k = 0; k < 4; ++k) {
      const double y = x - 2.0 - 3.0 * k, D = std::fabs(wp[k + 1] - wp[k]), s = wp[k + 1] < wp[k] ? -1 : 1, ta = vm / am, tt = D / vm + ta; if (y <= 0) {return;}
      if (!smooth || y >= tt) {p = wp[k + 1]; v = 0; continue;}
      if (y < ta) {p = wp[k] + s * 0.5 * am * y * y; v = s * am * y;} else if (y < tt - ta) {p = wp[k] + s * vm * (y - ta / 2); v = s * vm;}
      else {const double z = tt - y; p = wp[k + 1] - s * 0.5 * am * z * z; v = s * am * z;}
      return;
    }
  };
  NutRun n;
  r.run(14.5, [&](double) {
    const auto & st = r.esp->stepper(STEER_NUT); n.load = std::max(n.load, st.load_estimate()); n.ratio = std::max(n.ratio, std::fabs(st.tau_el) / std::max(1e-9, st.T_po));
    n.err = std::max(n.err, std::fabs(r.esp->q_true(STEER_NUT) - r.esp->core().axis(STEER_NUT).lim.p)); n.reach = std::min(n.reach, r.esp->q_true(STEER_NUT));
    for (int k = 0; k < 2 && kHasKingpinEncoders; ++k) {n.kp_err = std::max(n.kp_err, std::fabs(kingpin_angle(k, r.esp->core().kingpin_raw(k)) - r.esp->kingpin_true(k)));}   // SE6
  });
  n.slips = r.esp->stats().slip_events[STEER_NUT]; n.fault = r.esp->core().fault_code(); n.diverged = r.esp->diverged(); return n;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {std::fprintf(stderr, "usage: %s robot.xml motors.yaml\n", argv[0]); return 2;}
  const char * xml = argv[1], * motors = argv[2];

  // regression 2026-12-18: the one-board simulator answered as "all boards" (255) and the Pi refused it
  if (kNumBoards == 1) {Rig r(xml, motors); r.last.board = 99; r.run(0.1); char b[60]; std::snprintf(b, sizeof(b), "(board %d)", r.last.board); check(r.last.board == 0, "the board reports its own number", b);}

  std::printf("F1 slip correction (shoulder moving at 1 rad/s is held for N x 42 ms = N lost cycles, then released)\n");
  for (int cycles : {1, 3}) {
    const SlipRun s = slip_block(xml, motors, 42.0 * cycles); char buf[220];
    std::snprintf(buf, sizeof(buf), "(held %.0f ms: truth lost up to %ld cycles, firmware resync %d, fault %d, final error %.2f full steps)", 42.0 * cycles, s.truth_cycles, s.resync, s.fault, s.err_full_after);
    check(s.resync >= 1 && s.fault == 0 && s.err_full_after <= 1.0, cycles == 1 ? "1-cycle slip corrected" : "3-cycle slip corrected", buf);
  }
  {   // RULES amendment A7: with the re-base recovery a 5-cycle block is recoverable; a rotor that stays blocked is a fault by the rate rule
    const SlipRun s = slip_block(xml, motors, 210.0); char buf[220];
    std::snprintf(buf, sizeof(buf), "(held 210 ms: truth lost up to %ld cycles, resync %d, fault %d, final error %.2f full steps)", s.truth_cycles, s.resync, s.fault, s.err_full_after);
    check(s.fault == 0 && s.err_full_after <= 1.0, "a 210 ms block (5 cycles of plan) is recovered without a fault", buf);
    const SlipRun b = slip_block(xml, motors, 1500.0);
    std::snprintf(buf, sizeof(buf), "(held 1500 ms: resync %d, fault %d)", b.resync, b.fault);
    check(b.fault == F_STEP_LOSS_SHOULDER, "a rotor blocked for 1.5 s raises F_STEP_LOSS_SHOULDER (more than 5 re-bases in 1 s)", buf);
  }

  std::printf("F3 overload positive control (lift pushed with a force above the pull-out torque)\n");
  {
    Rig r(xml, motors); hold_pose(r); r.next_mode = ModeRequest::ENABLE; r.run(0.5);
    const double q0 = r.esp->q_true(LIFT); const double qe[3] = {r.esp->q_true(SHOULDER), r.esp->q_true(ELBOW), r.esp->q_true(WRIST_PITCH)};
    const double t0 = r.now() + 0.1;
    r.ref = [=](int i, double te, double & p, double & v) {v = 0; p = i == SHOULDER ? qe[0] : i == ELBOW ? qe[1] : i == WRIST_PITCH ? qe[2] : 0.0;
      if (i == LIFT) {const double x = std::max(0.0, te - t0); if (x < 0.5) {p = q0 + 0.04 * x * x; v = 0.08 * x;} else {p = q0 + 0.04 * (x - 0.25); v = 0.04;}}};
    r.run(1.0);
    r.run(0.06, [&](double) {r.esp->inject_force(LIFT, -900.0);});           // T_po K = 408 N at standstill, less at speed
    r.esp->inject_force(LIFT, 0.0); r.run(1.5);
    const long slips = r.esp->stats().slip_events[LIFT]; const int resync = r.esp->core().resync_count(); const int fault = r.esp->core().fault_code();
    char b[160]; std::snprintf(b, sizeof(b), "(truth slip events %ld, firmware resync %d, fault %d)", slips, resync, fault);
    check(slips >= 1, "truth shows a slip", b); check(resync >= 1 || fault != 0, "the firmware saw it", b);
  }

  std::printf("F4 E-stop with real physics\n");
  {
    Rig r(xml, motors); hold_pose(r); r.next_mode = ModeRequest::ENABLE; r.run(0.5);
    check((r.last.status & ST_ENABLED) != 0, "enabled before the E-stop");
    const double lift0 = r.esp->q_true(LIFT), sh0 = r.esp->q_true(SHOULDER);
    r.esp->set_estop(true);
    r.run(5.0, [&](double) {r.esp->inject_force(SHOULDER, 0.12);});         // 0.12 N m on the shoulder: above its detent (0.02 K = 0.06 N m)
    char b[160]; std::snprintf(b, sizeof(b), "(lift moved %.3f mm, shoulder moved %.4f rad)", (r.esp->q_true(LIFT) - lift0) * 1e3, r.esp->q_true(SHOULDER) - sh0);
    check(std::fabs(r.esp->q_true(LIFT) - lift0) <= 1e-4, "the lift holds (<= 0.1 mm in 5 s)", b);
    check(std::fabs(r.esp->q_true(SHOULDER) - sh0) > 0.02, "the shoulder is free (de-energised)", b);
    check((r.last.status & ST_ESTOP) != 0 && (r.last.status & ST_ENABLED) == 0, "status: E-stop, not enabled");
    check((r.last.status & ST_POS_VALID_ARM) != 0, "arm position stays valid (encoders keep counting)");
    r.esp->inject_force(SHOULDER, 0.0); r.esp->set_estop(false); r.run(0.5);
    check((r.last.status & ST_ENABLED) == 0, "releasing the E-stop does not re-enable");
    r.next_mode = ModeRequest::ENABLE; r.run(0.2);
    check((r.last.status & ST_ENABLED) != 0, "ENABLE from the Pi re-enables");
  }

  std::printf("F5 watchdog (command stream stops while the shoulder moves at 1 rad/s)\n");
  {
    Rig r(xml, motors); hold_pose(r); r.next_mode = ModeRequest::ENABLE; r.run(0.5);
    const double q0 = r.esp->q_true(SHOULDER); shoulder_ramp(r, r.now() + 0.1, q0); r.run(1.5);
    const double t_last = r.now() + kLeadTime; const double q_last = q0 + (t_last - (r.now() - 1.5 + 0.1)) - 0.25;   // reference at the last queued setpoint
    r.send_cmds = false; r.run(1.5);
    const double travel = r.esp->q_true(SHOULDER) - q_last, brake = 1.0 * 1.0 / (2.0 * kAxes[SHOULDER].a_max);
    char b[200]; std::snprintf(b, sizeof(b), "(travel beyond the last setpoint %.4f rad, braking distance v^2/(2 a_max) = %.4f rad)", travel, brake);
    check(travel <= 1.10 * brake + 0.02, "no overshoot beyond the braking distance", b);
    check(std::fabs(r.esp->qd_true(SHOULDER)) < 0.01, "stopped");
  }

  std::printf("F6 servo path (pitch ramp 0 -> 0.5 rad at 1 rad/s through the 50 Hz pulse)\n");
  {
    Rig r(xml, motors); hold_pose(r); r.next_mode = ModeRequest::ENABLE; r.run(0.5);
    const double qe[3] = {r.esp->q_true(LIFT), r.esp->q_true(SHOULDER), r.esp->q_true(ELBOW)}; const double t0 = r.now() + 0.1, p0 = r.esp->q_true(WRIST_PITCH);
    r.ref = [=](int i, double te, double & p, double & v) {v = 0; p = i == LIFT ? qe[0] : i == SHOULDER ? qe[1] : i == ELBOW ? qe[2] : 0.0;
      if (i == WRIST_PITCH) {const double x = std::max(0.0, te - t0); const double s = std::min(1.0, x / 0.5); p = p0 + 0.5 * s; v = x < 0.5 ? 1.0 : 0.0;}};
    double lag_sum = 0.0; int n = 0;
    r.run(1.5, [&](double) {const double cmd = r.esp->core().axis(WRIST_PITCH).lim.p; if (r.esp->core().axis(WRIST_PITCH).lim.v > 0.5) {lag_sum += cmd - r.esp->q_true(WRIST_PITCH); ++n;}});
    r.run(1.0);
    const double fin = r.esp->q_true(WRIST_PITCH), cmd = r.esp->core().axis(WRIST_PITCH).lim.p;
    char b[200]; std::snprintf(b, sizeof(b), "(mean lag while moving %.4f rad, final error %.4f rad = %.2f deg, fault %d)", n ? lag_sum / n : 0.0, cmd - fin, (cmd - fin) * 57.2958, r.esp->core().fault_code());
    check(r.esp->core().fault_code() == 0, "no fault", b);
    check(std::fabs(cmd - fin) < 0.03, "truth follows the planned command (within 0.03 rad: deadband + droop), final error reported", b);
  }

  std::printf("F7 steering nut while rolling at 0.2 m/s (RULES A11)\n");
  for (bool smooth : {true, false}) {
    const NutRun n = nut_profile(xml, motors, smooth); double half = n.load;
    if (argc > 3) {half = nut_profile(xml, argv[3], smooth).load;}               // argv[3]: motors.yaml with half the time step
    char b[260]; std::snprintf(b, sizeof(b), "(%s: slip events %ld, true - executed %.2f um, load %.1f N, at half the time step %.1f N, %.0f %% of T_po, reached %.2f mm, fault %d)",
      smooth ? "smooth" : "steps", n.slips, 1e6 * n.err, n.load, half, 100 * n.ratio, 1e3 * n.reach, n.fault);
    check(n.slips == 0 && n.fault == 0 && !n.diverged && n.reach < -12.4e-3, "no lost step, no fault, no divergence, the nut gets there", b);
    check(n.err <= 6.25e-6, "true nut within 1 full step of the executed one"); check(n.load <= 140.0, "nut load <= 140 N");
    check(argc > 3 && std::fabs(half - n.load) <= 0.25 * n.load, "load independent of the time step (25 %)");
    if (kHasKingpinEncoders) {char e[120]; std::snprintf(e, sizeof(e), "(largest %.3f deg)", n.kp_err * 180.0 / M_PI);
      check(n.kp_err <= 0.4 * M_PI / 180.0, "SE6 steering encoders: measured kingpin angle within 0.4 deg of the truth", e);}
  }

  std::printf("drive check (flat ground, 0.2 m/s step after the ramp, firmware DriveLoop + DC model + MuJoCo)\n");
  {
    Rig r(xml, motors); hold_pose(r); r.next_mode = ModeRequest::ENABLE; r.run(0.5);
    const double rw = 0.103, t0 = r.now() + 0.1; double carrier = 0.0, last = t0 - 0.03; double vmax = 0.0;
    const double qe[4] = {r.esp->q_true(LIFT), r.esp->q_true(SHOULDER), r.esp->q_true(ELBOW), r.esp->q_true(WRIST_PITCH)};
    auto vfun = [&](double te) {return std::min(std::max(0.0, te - t0) * 0.4 / rw, 0.2 / rw);};
    r.ref = [&](int i, double te, double & p, double & v) {
      v = 0; p = i == LIFT ? qe[0] : i == SHOULDER ? qe[1] : i == ELBOW ? qe[2] : i == WRIST_PITCH ? qe[3] : 0.0;
      if (i == DRIVE) {carrier += vfun(te) * std::max(0.0, te - last); last = te; p = carrier; v = vfun(te);}};
    const double x0 = r.esp->data()->qpos[r.esp->model()->jnt_qposadr[mj_name2id(r.esp->model(), mjOBJ_JOINT, "base_free")]];
    r.run(6.0, [&](double) {vmax = std::max(vmax, 0.5 * (r.esp->qd_true(SHOULDER) * 0 + r.esp->data()->qvel[r.esp->model()->jnt_dofadr[mj_name2id(r.esp->model(), mjOBJ_JOINT, "base_free")]]));});
    const double x1 = r.esp->data()->qpos[r.esp->model()->jnt_qposadr[mj_name2id(r.esp->model(), mjOBJ_JOINT, "base_free")]];
    const double v_end = r.esp->data()->qvel[r.esp->model()->jnt_dofadr[mj_name2id(r.esp->model(), mjOBJ_JOINT, "base_free")]];
    char b[200]; std::snprintf(b, sizeof(b), "(base moved %.3f m in 6 s, speed at the end %.3f m/s, duty %.2f, fault %d)", x1 - x0, v_end, r.esp->core().drive_duty(), r.esp->core().fault_code());
    check(std::fabs(v_end - 0.2) < 0.02 && r.esp->core().fault_code() == 0, "reaches and holds 0.2 m/s", b);
  }

  // two_esp32 RULES B7 / B8 (2026-12-15): the wrist encoder closes the loop on the servo's sag. First three step-3 T3 poses.
  std::printf("B7/B8 wrist sag at the T3 poses (truth - plan) with the encoder trim, and without it as the positive control\n");
  {
    const double pose[3][4] = {{0.05, 0.6, 0.9, -1.0}, {0.05, -0.4, 1.2, 0.0}, {0.05, 0.3, -1.0, 1.0}};
    double worst_off = 0.0;
    for (bool trim : {true, false}) {
      for (int k = 0; k < 3; ++k) {
        Rig r(xml, motors); r.esp->core_mut().set_trim_enabled(trim); hold_pose(r); r.next_mode = ModeRequest::ENABLE; r.run(0.3);
        const double t0 = r.now() + 0.1, T = 4.0; const int ax[4] = {LIFT, SHOULDER, ELBOW, WRIST_PITCH};
        double q0[4]; for (int j = 0; j < 4; ++j) {q0[j] = r.esp->q_true(ax[j]);}
        r.ref = [&](int i, double te, double & p, double & v) {
          p = v = 0; const double x = std::min(T, std::max(0.0, te - t0));
          for (int j = 0; j < 4; ++j) {if (ax[j] == i) {const double d = pose[k][j] - q0[j]; p = q0[j] + d * 0.5 * (1 - std::cos(M_PI * x / T)); v = x > 0 && x < T ? d * 0.5 * M_PI / T * std::sin(M_PI * x / T) : 0.0;}}};
        r.run(0.1 + kLeadTime + T + 0.5);                                         // 0.5 s after the plan stops
        double lo = 1e9, hi = -1e9, worst = 0.0;
        r.run(5.0, [&](double) {const double e = (r.esp->q_true(WRIST_PITCH) - r.esp->core().axis(WRIST_PITCH).lim.p) * 180.0 / M_PI; lo = std::min(lo, e); hi = std::max(hi, e); worst = std::max(worst, std::fabs(e));});
        const double rep = std::fabs(r.last.axis[WRIST_PITCH].pos - r.esp->q_true(WRIST_PITCH)) * 180.0 / M_PI;
        char b[220]; std::snprintf(b, sizeof(b), "(pose %d: error %.3f..%.3f deg, peak-to-peak %.3f, reported - truth %.3f deg, trim %.3f deg, fault %d)", k + 1, lo, hi, hi - lo, rep,
          r.esp->core().axis(WRIST_PITCH).trim * 180.0 / M_PI, r.esp->fault_code());
        if (trim) {
          check(worst <= 0.365 && hi - lo <= 0.2 && r.esp->fault_code() == 0, "with the trim: <= 0.365 deg, no hunting", b);
          check(rep <= 0.088 * 1.01, "reported = truth within one encoder count");
        } else {worst_off = std::max(worst_off, worst); std::printf("  [info] without the trim %s\n", b);}
      }
    }
    char b[80]; std::snprintf(b, sizeof(b), "(worst %.3f deg)", worst_off); check(worst_off > 0.365, "positive control: without the trim the limit is exceeded", b);
  }

  std::printf("%s\n", g_fail == 0 ? "ALL PASS" : "FAILURES");
  return g_fail == 0 ? 0 : 1;
}
