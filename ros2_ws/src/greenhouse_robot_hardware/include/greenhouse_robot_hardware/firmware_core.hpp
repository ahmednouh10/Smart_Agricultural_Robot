// Portable ESP32 firmware core: setpoint queue + interpolation + limiter + step-loss closed loop + watchdog/E-stop.
// Hardware-free (no timers, GPIO or ISRs). The ESP32 firmware calls it from its 1 kHz control task and feeds
// step_target() / planned_pos() to the step generator, PWM and speed loop; the fake ESP32 (CI, dry runs) and later the
// MuJoCo actuator models run the SAME code with a plant model. C++17, no heap, no STL containers.
// Normative behaviour: PROTOCOL.md section 5.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "greenhouse_robot_hardware/hw_config.hpp"
#include "greenhouse_robot_hardware/protocol.hpp"
#include "greenhouse_robot_hardware/kinematics.hpp"

namespace gh_hw
{

inline double clampd(double x, double lo, double hi) {return x < lo ? lo : (x > hi ? hi : x);}

// Ring buffer of timestamped setpoints for one axis, cubic-Hermite interpolation between them.
class SetpointQueue
{
public:
  static constexpr int N = 32;
  enum class Sample { EMPTY, WAIT, OK, UNDERRUN };
  void clear() {n_ = 0; head_ = 0;}
  int size() const {return n_;}
  void push(uint64_t t_us, double q, double qd)
  {
    if (n_ > 0 && t_us <= at(n_ - 1).t) {at(n_ - 1) = {t_us, q, qd}; return;}   // non-increasing time: replace the tail
    if (n_ == N) {head_ = (head_ + 1) % N; --n_;}
    at(n_++) = {t_us, q, qd};
  }
  // EMPTY: nothing queued. WAIT: the first setpoint is still in the future (hold). UNDERRUN: past the last setpoint
  // (q = last setpoint). OK: q, qd interpolated.
  Sample sample(uint64_t t, double & q, double & qd)
  {
    while (n_ >= 2 && at(1).t <= t) {head_ = (head_ + 1) % N; --n_;}
    if (n_ == 0) {return Sample::EMPTY;}
    const P & a = at(0);
    if (t < a.t) {return Sample::WAIT;}
    if (n_ == 1) {q = a.q; qd = 0.0; return Sample::UNDERRUN;}
    const P & b = at(1);
    const double h = (b.t - a.t) * 1e-6, s = (t - a.t) * 1e-6 / h, s2 = s * s, s3 = s2 * s;
    q = (2 * s3 - 3 * s2 + 1) * a.q + (s3 - 2 * s2 + s) * h * a.qd + (-2 * s3 + 3 * s2) * b.q + (s3 - s2) * h * b.qd;
    qd = ((6 * s2 - 6 * s) * (a.q - b.q)) / h + (3 * s2 - 4 * s + 1) * a.qd + (3 * s2 - 2 * s) * b.qd;
    return Sample::OK;
  }

private:
  struct P {uint64_t t; double q, qd;};
  P & at(int i) {return buf_[(head_ + i) % N];}
  P buf_[N]{}; int n_ = 0, head_ = 0;
};

// Second-order follower (p_ref = reference at the END of the tick): reaches the reference exactly when that is possible within |v| <= vmax, |a| <= amax
// (amax 0 = no limit); otherwise it closes the gap at the limits without overshoot. In normal operation the planner
// already respects the tighter planning limits, so the clamp never acts; when it does, clamped is set for that tick
// and the firmware counts it (StateMsg::clamp_count) instead of hiding it.
struct Limiter
{
  double p = 0.0, v = 0.0; bool clamped = false;
  void reset(double pos) {p = pos; v = 0.0;}
  void step(double p_ref, double v_ref, double dt, double vmax, double amax)
  {
    const double v_exact = (p_ref - p) / dt;                  // p_ref is sampled at the END of the tick: exact tracking
    double v_des = v_exact;
    if (amax > 0) {                                           // braking cap relative to the reference
      const double e = p_ref - p, cap = std::sqrt(2.0 * amax * std::fabs(e));
      if (std::fabs(v_des - v_ref) > cap && std::fabs(v_des - v_ref) > amax * dt) {v_des = v_ref + std::copysign(cap, e);}
    }
    double v_new = clampd(v_des, -vmax, vmax);
    if (amax > 0) {v_new = clampd(v_new, v - amax * dt, v + amax * dt);}
    clamped = std::fabs(v_new - v_exact) > 1e-9 * (1.0 + std::fabs(v_exact));
    p += v_new * dt; v = v_new;
  }
  void brake(double dt, double amax)                          // decelerate to rest at the maximum rate, then hold
  {
    const double dv = (amax > 0 ? amax : 1e9) * dt;
    const double v_new = std::fabs(v) <= dv ? 0.0 : v - std::copysign(dv, v);
    p += 0.5 * (v + v_new) * dt; v = v_new;
  }
};

// Drive speed loop (VEL_LOOP axis, PROTOCOL.md section 3): wheel speeds from the encoder counts over a short window, then
//   duty = (v_ref + tau_ff a_ref) / w_c0 * (V_nominal / V_battery) + kp e + ki int(e) + kd (v_ref - v_meas),
// e = planned carrier position - measured carrier position (mean of the two rear wheel counts) [rad of wheel].
// The reference is the limiter output of the axis, so the planning clamps apply. No rolling-resistance or slope feed-forward
// (not approved). Gains are CANDIDATE (hw_config.hpp kDriveLoop). Anti-windup: no integration while the duty saturates in the
// direction of the error. Modes: DRIVE (PWM duty), BRAKE (motor terminals shorted, duty 0), COAST (open).
class DriveLoop
{
public:
  enum class Mode : uint8_t { DRIVE = 0, BRAKE = 1, COAST = 2 };
  static constexpr int R = 64;
  void reset(int32_t c0, int32_t c1)
  {
    for (int k = 0; k < 2; ++k) {for (int i = 0; i < R; ++i) {hist_[k][i] = k == 0 ? c0 : c1;} vel_[k] = 0.0;}
    head_ = 0; integ_ = 0.0; duty_ = 0.0; mode_ = Mode::BRAKE; prev_v_ref_ = 0.0; first_ = true;
    p_meas_ = 0.5 * (static_cast<double>(c0) + c1) / cpr();
  }
  // every tick, with the wheel encoder counts
  void sample(int32_t c0, int32_t c1, double dt)
  {
    head_ = (head_ + 1) % R; hist_[0][head_] = c0; hist_[1][head_] = c1;
    const int w = kDriveLoop.vel_window_ticks, old = (head_ - w + R) % R;
    for (int k = 0; k < 2; ++k) {vel_[k] = static_cast<double>(hist_[k][head_] - hist_[k][old]) / (w * dt) / cpr();}
    p_meas_ = 0.5 * (static_cast<double>(c0) + c1) / cpr();
  }
  // active = closed loop on the reference; otherwise brake (or coast)
  double update(bool active, Mode idle_mode, double p_ref, double v_ref, double dt, double battery_v)
  {
    if (!active) {integ_ = 0.0; duty_ = 0.0; mode_ = idle_mode; prev_v_ref_ = v_ref; first_ = true; return duty_;}
    const DriveLoopConfig & c = kDriveLoop;
    const double a_ref = first_ ? 0.0 : (v_ref - prev_v_ref_) / dt; prev_v_ref_ = v_ref; first_ = false;
    const double e = clampd(p_ref - p_meas_, -c.err_limit, c.err_limit), v_meas = 0.5 * (vel_[0] + vel_[1]);
    const double vb = battery_v > 1.0 ? battery_v : c.v_nominal, comp = c.v_nominal / vb;
    const double ff = (v_ref + c.tau_ff * a_ref) / c.w_c0 * comp;
    // static-friction (dead-band) compensation: in the direction of motion, or of the error when the reference is at rest (> 1.5 counts)
    const double db = (std::fabs(v_ref) > 1e-3) ? std::copysign(c.deadband, v_ref) : (std::fabs(e) > 1.5 / cpr() ? std::copysign(c.deadband, e) : 0.0);
    double u = ff + db + c.kp * e + c.ki * integ_ + c.kd * (v_ref - v_meas);
    const double usat = clampd(u, -1.0, 1.0);
    const bool pushing = (u > 1.0 && e > 0.0) || (u < -1.0 && e < 0.0);
    if (!pushing && c.ki > 0.0) {integ_ = clampd(integ_ + e * dt, -c.i_limit / c.ki, c.i_limit / c.ki);}
    duty_ = usat; mode_ = Mode::DRIVE; return duty_;
  }
  double duty() const {return duty_;}
  double integral_duty() const {return kDriveLoop.ki * integ_;}   // ki * integral of the error [duty] (diagnostics, anti-windup check)
  Mode mode() const {return mode_;}
  double wheel_vel(int k) const {return vel_[k];}
  double carrier_pos() const {return p_meas_;}
  int32_t wheel_counts(int k) const {return hist_[k][head_];}

private:
  static double cpr() {return kAxes[DRIVE].counts_per_unit;}   // counts per rad of wheel
  int32_t hist_[2][R]{}; int head_ = 0; double vel_[2] = {0.0, 0.0};
  double integ_ = 0.0, duty_ = 0.0, p_meas_ = 0.0, prev_v_ref_ = 0.0; Mode mode_ = Mode::BRAKE; bool first_ = true;
};

struct AxisCore
{
  const AxisConfig * cfg = nullptr;
  SetpointQueue q;
  Limiter lim;                 // planned position / velocity (what the actuator is driven to)
  AxisCmd cmd = AxisCmd::HOLD;
  int64_t offset = 0;          // microsteps: joint position = (emitted steps + offset) / steps_per_unit
  int32_t counts = 0;          // encoder counts (hardware; the fake derives them from its plant)
  bool underrun = false;
  double enc_prev = 0.0, enc_vel = 0.0;   // encoder position / filtered velocity (10 ms) for the re-base
  double err_prev = 0.0;       // last encoder - planned error [full steps] (jump detection)
  int gap_ticks = 0;           // ticks the planned position and the encoder are further apart than the fault threshold
  uint64_t resync_t[8] = {};   // ticks of the last re-bases (rate rule)
  int resync_n = 0;
  double trim = 0.0;           // servo with encoder: correction added to the pulse target [rad]
  int track_ticks = 0;         // servo with encoder: ticks beyond the tracking-fault error

  void init(const AxisConfig & c, double pos)
  {
    cfg = &c; lim.reset(pos); q.clear(); offset = 0; enc_prev = pos; enc_vel = 0.0; err_prev = 0.0; gap_ticks = 0; resync_n = 0; trim = 0.0; track_ticks = 0;
    counts = static_cast<int32_t>(std::lround(pos * c.counts_per_unit));
  }
  bool stepper() const {return cfg->mode == AxisMode::STEP_STREAM;}
  bool meas_ok = true;          // the encoder reading is current (steering nut: both kingpin encoders answered recently)
  bool has_encoder() const {return cfg->counts_per_unit > 0.0 && meas_ok;}
  bool servo_with_encoder() const {return cfg->mode == AxisMode::SERVO_PWM && has_encoder();}
  double servo_target() const {return lim.p + trim;}   // what the pulse width asks for
  // emitted-step target for the step generator (it emits target - emitted steps each tick)
  int32_t step_target() const {return static_cast<int32_t>(std::llround(lim.p * cfg->steps_per_unit) - offset);}
  double step_pos() const {return (static_cast<double>(step_target()) + offset) / cfg->steps_per_unit;}
  double encoder_pos() const {return counts / cfg->counts_per_unit;}
  double measured_pos() const {return has_encoder() ? encoder_pos() : lim.p;}
};

class FirmwareCore
{
public:
  // board: which of the two ESP32s this is; it runs only the axes hw_config.hpp gives to that board (BOARD_ALL: every axis, unit tests)
  explicit FirmwareCore(uint8_t board = BOARD_ALL) : board_(board) {for (int i = 0; i < kNumAxes; ++i) {ax_[i].init(kAxes[i], clampd(0.0, kAxes[i].lower, kAxes[i].upper));} ax_[STEER_NUT].meas_ok = !kHasKingpinEncoders;}

  // ---- inputs -------------------------------------------------------------------------------------------------------
  void on_command(const CommandMsg & m, uint64_t now_us)
  {
    last_cmd_us_ = now_us; echo_host_ = m.host_time_us; echo_rx_ = now_us; watchdog_ = false;
    switch (m.mode) {
      case ModeRequest::ENABLE: if (!estop_ && !fault_) {enabled_ = true;} break;
      case ModeRequest::HOLD: enabled_ = false; cancel_homing(); break;
      case ModeRequest::CLEAR_FAULT: if (!estop_) {fault_ = false; fault_code_ = F_NONE;} break;
      case ModeRequest::HOME_ARM: if (!estop_ && !fault_ && owns(LIFT)) {homing_arm_ = true;} break;
      case ModeRequest::HOME_STEER: if (!estop_ && !fault_ && owns(STEER_NUT)) {homing_steer_ = true;} break;
      default: break;
    }
    for (int i = 0; i < kNumAxes; ++i) {
      if (!owns(i)) {continue;}
      ax_[i].cmd = m.axis[i].cmd;
      if (m.axis[i].cmd == AxisCmd::TRACK) {ax_[i].q.push(m.t_exec_us, m.axis[i].ref, m.axis[i].ref_dot);} else {ax_[i].q.clear();}
    }
  }
  void set_estop(bool pressed)
  {
    if (pressed && !estop_) {
      enabled_ = false; cancel_homing();
      for (int i = 0; i < kNumAxes; ++i) {
        ax_[i].q.clear(); ax_[i].lim.v = 0.0;
        // A de-energised stepper WITHOUT encoder can be moved by hand: its position is no longer known. With an
        // encoder (arm, student 2026-11-26) the position stays known; the lift keeps its holding current.
        if (ax_[i].stepper() && !kAxes[i].hold_on_estop && !ax_[i].has_encoder()) {invalidate(i);}
      }
    }
    estop_ = pressed;
  }
  void set_encoder(int i, int32_t counts) {ax_[i].counts = counts;}
  // steering-angle encoders (student 2026-12-18): raw counts of the right / left kingpin encoder after every I2C mux sweep; ok = both answered
  void set_kingpins(int32_t right, int32_t left, bool ok, uint64_t now_us) {kp_counts_[0] = right; kp_counts_[1] = left; if (ok) {kp_ok_us_ = now_us; kp_seen_ = true;}}
  // calibrated kingpin angle [rad] from the raw counts (gear: encoder turns per kingpin turn; absolute within one encoder turn)
  static double kingpin_angle(int k, int32_t counts) {return gh_hw::kingpin_angle(k, counts);}

  // ---- 1 kHz control tick -------------------------------------------------------------------------------------------
  void tick(uint64_t now_us, double dt)
  {
    ++tick_n_;
    if (kHasKingpinEncoders && owns(STEER_NUT)) {steering_from_kingpins(now_us);}
    if (enabled_ && now_us > last_cmd_us_ + static_cast<uint64_t>(kWatchdog * 1e6)) {watchdog_ = true;}
    underrun_any_ = false;
    for (int i = 0; i < kNumAxes; ++i) {
      if (!owns(i)) {continue;}
      AxisCore & a = ax_[i]; const AxisConfig & c = kAxes[i];
      if (a.servo_with_encoder()) {
        // a powered servo sags under load: following its encoder every tick would command the sag, sag again and walk down. Follow only
        // a wrist that was really moved (E-stop, by hand), so it never jumps back either.
        if ((estop_ || !enabled_) && std::fabs(a.encoder_pos() - a.lim.p) > kServoTrim.rebase_error) {a.lim.reset(clampd(a.encoder_pos(), c.lower, c.upper)); a.trim = 0.0;}
      } else if (estop_ || (a.has_encoder() && !enabled_)) {a.lim.reset(a.measured_pos());}   // track the real joint while idle
      double r = a.lim.p, rd = 0.0;
      SetpointQueue::Sample s = SetpointQueue::Sample::EMPTY;
      const bool live = enabled_ && !watchdog_ && !estop_ && !fault_ && a.cmd == AxisCmd::TRACK && valid(i);
      // sample at the end of this tick: the follower then moves with the reference's mean velocity over the tick and
      // never asks for more acceleration than the plan (sampling at the start and extrapolating overshoots it at
      // every acceleration jump of a time-optimal profile)
      if (live) {s = a.q.sample(now_us + static_cast<uint64_t>(dt * 1e6), r, rd);}
      a.underrun = s == SetpointQueue::Sample::UNDERRUN; underrun_any_ |= a.underrun;
      if (s == SetpointQueue::Sample::OK) {
        a.lim.step(clampd(r, c.lower, c.upper), rd, dt, c.v_max, c.a_max);
        if (a.lim.clamped) {++clamp_count_; clamp_axes_ |= static_cast<uint8_t>(1u << i);}
      } else if (!estop_) {
        a.lim.brake(dt, c.a_max);   // wait / underrun / hold / watchdog / fault: decelerate to rest, then hold
      }
      if (a.stepper() && a.has_encoder() && enabled_ && !estop_) {check_step_loss(i);}
      if (a.servo_with_encoder() && enabled_ && !estop_ && !fault_) {servo_trim(a, dt);}
      if (a.has_encoder()) {const double e = a.encoder_pos(); a.enc_vel += 0.1 * ((e - a.enc_prev) / dt - a.enc_vel); a.enc_prev = e;}   // 10 ms filter, AFTER the check: a jump does not pollute the re-base velocity
    }
    if (fault_) {cancel_homing();}
    drive_tick(now_us, dt);
    servo_frame(now_us);
  }

  // ---- drive loop + servo outputs (step 3) ---------------------------------------------------------------------------
  // rear wheel encoder counts (right, left) and the battery voltage, set by the hardware each tick before tick()
  void set_wheel_counts(int32_t right, int32_t left)
  {
    wheel_c_[0] = right; wheel_c_[1] = left; wheels_set_ = true;
    ax_[DRIVE].counts = static_cast<int32_t>(std::lround(0.5 * (static_cast<double>(right) + left)));   // carrier = mean of the wheels
  }
  void set_battery(double v) {battery_v_ = v;}   // NaN = not measured (also the value until the first call): never send an assumed voltage
  // IMU sample (base board): rad/s and m/s^2 in the sensor frame, raw, no bias removed
  void set_imu(const std::array<double, 3> & gyro, const std::array<double, 3> & accel) {gyro_ = gyro; accel_ = accel;}
  double drive_duty() const {return drive_.duty();}
  DriveLoop::Mode drive_mode() const {return drive_.mode();}
  const DriveLoop & drive_loop() const {return drive_;}
  // PWM pulse width [us] of a servo axis (WRIST_PITCH, SHEAR) as latched at the last 50 Hz frame: 1 us resolution, 500..2500
  double servo_pwm_us(int axis) const {return servo_us_[axis == WRIST_PITCH ? 0 : 1];}

  void set_trim_enabled(bool on) {trim_on_ = on;}   // tests only (two_esp32 RULES B8: the sag without the correction)

  // ---- outputs ------------------------------------------------------------------------------------------------------
  StateMsg state(uint64_t now_us) const
  {
    StateMsg s; s.board = board_; s.esp_time_us = now_us; s.echo_host_us = echo_host_; s.echo_rx_esp_us = echo_rx_;
    s.status = static_cast<uint16_t>((enabled_ ? ST_ENABLED : 0) | (estop_ ? ST_ESTOP : 0) | (watchdog_ ? ST_WATCHDOG : 0) |
      (fault_ ? ST_FAULT : 0) | (pos_valid_arm_ ? ST_POS_VALID_ARM : 0) | (pos_valid_steer_ ? ST_POS_VALID_STEER : 0) |
      ((homing_arm_ || homing_steer_) ? ST_HOMING : 0) | (underrun_any_ ? ST_QUEUE_UNDERRUN : 0) | (kp_fresh_ ? ST_KINGPIN_OK : 0));
    s.kingpin_counts[0] = kp_counts_[0]; s.kingpin_counts[1] = kp_counts_[1];
    s.fault_code = fault_code_; s.clamp_count = clamp_count_; s.clamp_axes = clamp_axes_; clamp_axes_ = 0;
    int depth = 0; for (const auto & a : ax_) {depth = a.q.size() > depth ? a.q.size() : depth;}
    s.queue_depth = static_cast<uint8_t>(depth);
    for (int i = 0; i < kNumAxes; ++i) {
      if (!owns(i)) {continue;}
      const AxisCore & a = ax_[i];
      s.axis[i].steps = a.stepper() ? a.step_target() : 0; s.axis[i].counts = a.counts;
      s.axis[i].pos = static_cast<float>(a.measured_pos()); s.axis[i].vel = static_cast<float>(a.lim.v);
    }
    if (wheels_set_ && owns(DRIVE)) {
      for (int k = 0; k < 2; ++k) {s.wheel_counts[k] = drive_.wheel_counts(k); s.wheel_vel[k] = static_cast<float>(drive_.wheel_vel(k));}
    }
    s.drive_duty = static_cast<float>(drive_.duty()); s.battery_v = owns(DRIVE) ? static_cast<float>(battery_v_) : 0.f;   // measured on the base board, NaN = not measured
    if (owns(DRIVE)) {for (int k = 0; k < 3; ++k) {s.gyro[k] = static_cast<float>(gyro_[k]); s.accel[k] = static_cast<float>(accel_[k]);}}   // so is the IMU
    return s;
  }
  const AxisCore & axis(int i) const {return ax_[i];}
  uint8_t board() const {return board_;}
  bool owns(int i) const {return board_ == BOARD_ALL || kAxisBoard[i] == board_;}
  bool enabled() const {return enabled_;}
  bool fault() const {return fault_;}
  bool watchdog() const {return watchdog_;}
  uint16_t fault_code() const {return fault_code_;}
  uint16_t resync_count() const {return resync_count_;}
  uint16_t clamp_count() const {return clamp_count_;}
  bool estop() const {return estop_;}
  bool homing_arm() const {return homing_arm_;}
  bool homing_steer() const {return homing_steer_;}
  bool valid(int i) const {return i == STEER_NUT ? pos_valid_steer_ : (i <= ELBOW ? pos_valid_arm_ : true);}
  // Homing finished for the arm group or the steering nut (real firmware: switch edge + step-phase snap).
  void homed_arm(const double pos[3]) {if (!owns(LIFT)) {return;} for (int i = 0; i <= ELBOW; ++i) {ax_[i].init(kAxes[i], pos[i]);} pos_valid_arm_ = true; homing_arm_ = false;}
  void homed_steer(double pos) {if (!owns(STEER_NUT)) {return;} ax_[STEER_NUT].init(kAxes[STEER_NUT], pos); pos_valid_steer_ = true; homing_steer_ = false;}

private:
  // The two kingpin encoders measure the steering: their single-track angle, through the inverse CAD linkage table, is the nut position the
  // step-loss check compares with the executed steps (same re-base and fault rules as the arm). Absolute: a valid reading also makes the steering
  // position valid at power-up and after an E-stop without HOME_STEER. Left/right must fit the linkage table; an encoder that stops answering is a fault.
  void steering_from_kingpins(uint64_t now_us)
  {
    if (!kp_seen_) {kp_fresh_ = false; ax_[STEER_NUT].meas_ok = false; return;}
    kp_fresh_ = now_us - kp_ok_us_ <= static_cast<uint64_t>(kKingpinLostTime * 1e6); ax_[STEER_NUT].meas_ok = kp_fresh_;
    if (!kp_fresh_) {if (!fault_) {fault_ = true; fault_code_ = F_STEER_ENCODER_LOST; ax_[STEER_NUT].q.clear();} return;}
    const double ar = kingpin_angle(0, kp_counts_[0]), al = kingpin_angle(1, kp_counts_[1]);
    const double nut = nut_from_single_track(single_track(al, ar)); AxisCore & a = ax_[STEER_NUT];
    a.counts = static_cast<int32_t>(std::lround(nut * a.cfg->counts_per_unit));
    kp_mismatch_ = std::fabs(ar - right_from_nut(interp(kSteerLeft, kSteerNut, kSteerTableN, al)));   // the right wheel against what the linkage says for the left one
    kp_mm_ticks_ = kp_mismatch_ > kKingpinMismatch ? kp_mm_ticks_ + 1 : 0;
    if (kp_mm_ticks_ > 0) {a.meas_ok = false;}   // the two encoders disagree: do not re-base the steering on them (one of them is wrong); fault after kKingpinMismatchTime
    if (kp_mm_ticks_ > kKingpinMismatchTime * 1000.0 && !fault_) {fault_ = true; fault_code_ = F_STEER_MISMATCH; a.q.clear();}
    if (!pos_valid_steer_ && !homing_steer_ && !fault_) {a.init(kAxes[STEER_NUT], clampd(nut, kAxes[STEER_NUT].lower, kAxes[STEER_NUT].upper)); pos_valid_steer_ = true;}
  }
public:
  double kingpin_mismatch() const {return kp_mismatch_;}
  int32_t kingpin_raw(int k) const {return kp_counts_[k];}   // last raw reading (tests, simulation truth comparison)
  // raw counts an ideal encoder gives for a kingpin angle (fake ESP32, tests, simulation)
  static int32_t kingpin_counts(int k, double angle) {return gh_hw::kingpin_counts(k, angle);}

private:
  // An E-stop, HOLD or a fault ends a homing for good: nothing may start moving by itself when it is released or cleared (PROTOCOL.md 5.6).
  void cancel_homing() {homing_arm_ = false; homing_steer_ = false;}
  void invalidate(int i) {if (i == STEER_NUT) {pos_valid_steer_ = false;} else if (i <= ELBOW) {pos_valid_arm_ = false;}}
  // Closed loop on the encoder (PROTOCOL.md 5.5). A slip loses whole electrical cycles (4 full steps): the rotor sits at another
  // stable point of the field. Re-issuing the lost steps while the reference keeps moving makes the field run away from a rotor that
  // is at rest (found by the MuJoCo loop test F1), so the firmware RE-BASES instead: (a) the bookkeeping absorbs the lost cycles
  // without emitting a step (offset such that step_pos() == encoder_pos() and the emitted target is unchanged), (b) the follower
  // restarts from the encoder position and velocity, (c) it closes the gap to the moving reference through the limiter
  // (v_max, a_max). While the rotor stays blocked this repeats; too many re-bases, a persistent gap or a single large jump are faults.
  void check_step_loss(int i)
  {
    AxisCore & a = ax_[i]; const double usteps_per_full = a.cfg->microsteps;
    const double enc = a.encoder_pos(), full = a.cfg->steps_per_unit / usteps_per_full;
    const double err_full = (enc - a.step_pos()) * full;
    const bool nut = kHasKingpinEncoders && i == STEER_NUT;   // the steering is measured through the kingpin encoders: coarser, so its own thresholds
    const double band = nut ? kNutResyncBandFullSteps : kResyncBandFullSteps, limit = nut ? kNutStepLossFaultFullSteps : kStepLossFaultFullSteps;
    auto fault = [&]() {
      const int64_t emitted = a.step_target();                 // the emitted target must not move: a jump is a burst of steps in one tick
      fault_ = true; fault_code_ = static_cast<uint16_t>(F_STEP_LOSS_LIFT + i); invalidate(i);
      for (auto & b : ax_) {b.q.clear();}
      a.lim.reset(enc); a.offset = static_cast<int64_t>(std::llround(enc * a.cfg->steps_per_unit)) - emitted; a.gap_ticks = 0; a.err_prev = 0.0;
    };
    const bool jump = std::fabs(err_full - a.err_prev) > limit; a.err_prev = err_full;   // a single jump larger than the threshold
    if (std::fabs(err_full) > limit) {++a.gap_ticks;} else {a.gap_ticks = 0;}          // a persistent gap
    if (jump || a.gap_ticks > static_cast<int>(kFaultGapTime * 1000.0)) {fault(); return;}
    if (std::fabs(err_full) > band) {
      const int64_t emitted = a.step_target();
      a.lim.p = enc; a.lim.v = clampd(a.enc_vel, -a.cfg->v_max, a.cfg->v_max);
      a.offset = static_cast<int64_t>(std::llround(enc * a.cfg->steps_per_unit)) - emitted;
      ++resync_count_;
      a.resync_t[a.resync_n % 8] = tick_n_; ++a.resync_n;
      if (a.resync_n > kMaxResyncs) {                          // the (n-kMax)-th previous re-base is within the window?
        const uint64_t old = a.resync_t[(a.resync_n - 1 - kMaxResyncs) % 8];
        if (tick_n_ - old <= static_cast<uint64_t>(kResyncWindow * 1000.0)) {fault();}
      }
    }
  }

  // Servo with its own encoder: integrate the standing error into the pulse target, and fault when the joint does not follow at all.
  void servo_trim(AxisCore & a, double dt)
  {
    const ServoTrimConfig & c = kServoTrim; const double e = a.lim.p - a.encoder_pos();
    a.track_ticks = std::fabs(e) > c.fault_error ? a.track_ticks + 1 : 0;
    if (a.track_ticks > static_cast<int>(c.fault_time / dt)) {
      fault_ = true; fault_code_ = F_SERVO_TRACKING; for (auto & b : ax_) {b.q.clear();}
      a.lim.reset(a.encoder_pos()); a.trim = 0.0; a.track_ticks = 0; return;      // stop pushing: the target becomes where the joint is
    }
    if (trim_on_ && std::fabs(a.lim.v) <= c.rest_speed && std::fabs(e) > c.band) {a.trim = clampd(a.trim + c.ki * e * dt, -c.limit, c.limit);}
  }

  void drive_tick(uint64_t, double dt)
  {
    AxisCore & a = ax_[DRIVE];
    if (!wheels_set_ || !owns(DRIVE)) {return;}                                    // no wheel encoders wired (ideal fake): loop idle
    if (!drive_primed_) {drive_.reset(wheel_c_[0], wheel_c_[1]); drive_primed_ = true;}
    drive_.sample(wheel_c_[0], wheel_c_[1], dt);
    const bool active = enabled_ && !estop_ && !fault_ && a.cmd == AxisCmd::TRACK;
    DriveLoop::Mode idle = a.cmd == AxisCmd::COAST ? DriveLoop::Mode::COAST : DriveLoop::Mode::BRAKE;
    drive_.update(active, idle, a.lim.p, a.lim.v, dt, battery_v_);
  }
  void servo_frame(uint64_t now_us)
  {
    const uint64_t period = static_cast<uint64_t>(1e6 / kServoFrameHz);
    if (now_us < next_servo_us_) {return;}
    next_servo_us_ = (next_servo_us_ == 0 ? now_us : next_servo_us_) + period;
    if (next_servo_us_ <= now_us) {next_servo_us_ = now_us + period;}
    for (int k = 0; k < 2; ++k) {
      const AxisConfig & c = kAxes[k == 0 ? WRIST_PITCH : SHEAR];
      const double us = c.pwm_center_us + c.dir * c.pwm_us_per_rad * ax_[k == 0 ? WRIST_PITCH : SHEAR].servo_target();
      servo_us_[k] = clampd(std::floor(us / kPwmResolutionUs + 0.5) * kPwmResolutionUs, 500.0, 2500.0);
    }
  }

  uint8_t board_; bool trim_on_ = true; AxisCore ax_[kNumAxes];
  DriveLoop drive_; int32_t wheel_c_[2] = {0, 0}; bool wheels_set_ = false, drive_primed_ = false; double battery_v_ = std::numeric_limits<double>::quiet_NaN(); std::array<double, 3> gyro_{}, accel_{};
  double servo_us_[2] = {1500.0, 1500.0}; uint64_t next_servo_us_ = 0;
  bool enabled_ = false, estop_ = false, watchdog_ = false, fault_ = false, homing_arm_ = false, homing_steer_ = false;
  bool pos_valid_arm_ = false, pos_valid_steer_ = false, underrun_any_ = false;
  int32_t kp_counts_[2] = {0, 0}; uint64_t kp_ok_us_ = 0; bool kp_seen_ = false, kp_fresh_ = false; int kp_mm_ticks_ = 0; double kp_mismatch_ = 0.0;
  uint64_t tick_n_ = 0;
  uint16_t fault_code_ = F_NONE, clamp_count_ = 0, resync_count_ = 0;
  mutable uint8_t clamp_axes_ = 0;   // reset when a STATE is built
  uint64_t last_cmd_us_ = 0, echo_host_ = 0, echo_rx_ = 0;
};

}  // namespace gh_hw
