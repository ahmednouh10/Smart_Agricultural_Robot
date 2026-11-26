// Portable ESP32 firmware core: setpoint queue + interpolation + limiter + step-loss closed loop + watchdog/E-stop.
// Hardware-free (no timers, GPIO or ISRs). The ESP32 firmware calls it from its 1 kHz control task and feeds
// step_target() / planned_pos() to the step generator, PWM and speed loop; the fake ESP32 (CI, dry runs) and later the
// MuJoCo actuator models run the SAME code with a plant model. C++17, no heap, no STL containers.
// Normative behaviour: PROTOCOL.md section 5.
#pragma once
#include <cmath>
#include <cstdint>

#include "greenhouse_robot_hardware/hw_config.hpp"
#include "greenhouse_robot_hardware/protocol.hpp"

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

struct AxisCore
{
  const AxisConfig * cfg = nullptr;
  SetpointQueue q;
  Limiter lim;                 // planned position / velocity (what the actuator is driven to)
  AxisCmd cmd = AxisCmd::HOLD;
  int64_t offset = 0;          // microsteps: joint position = (emitted steps + offset) / steps_per_unit
  int32_t counts = 0;          // encoder counts (hardware; the fake derives them from its plant)
  bool underrun = false;

  void init(const AxisConfig & c, double pos)
  {
    cfg = &c; lim.reset(pos); q.clear(); offset = 0;
    counts = static_cast<int32_t>(std::lround(pos * c.counts_per_unit));
  }
  bool stepper() const {return cfg->mode == AxisMode::STEP_STREAM;}
  bool has_encoder() const {return cfg->counts_per_unit > 0.0;}
  // emitted-step target for the step generator (it emits target - emitted steps each tick)
  int32_t step_target() const {return static_cast<int32_t>(std::llround(lim.p * cfg->steps_per_unit) - offset);}
  double step_pos() const {return (static_cast<double>(step_target()) + offset) / cfg->steps_per_unit;}
  double encoder_pos() const {return counts / cfg->counts_per_unit;}
  double measured_pos() const {return has_encoder() ? encoder_pos() : lim.p;}
};

class FirmwareCore
{
public:
  FirmwareCore() {for (int i = 0; i < kNumAxes; ++i) {ax_[i].init(kAxes[i], clampd(0.0, kAxes[i].lower, kAxes[i].upper));}}

  // ---- inputs -------------------------------------------------------------------------------------------------------
  void on_command(const CommandMsg & m, uint64_t now_us)
  {
    last_cmd_us_ = now_us; echo_host_ = m.host_time_us; echo_rx_ = now_us; watchdog_ = false;
    switch (m.mode) {
      case ModeRequest::ENABLE: if (!estop_ && !fault_) {enabled_ = true;} break;
      case ModeRequest::HOLD: enabled_ = false; break;
      case ModeRequest::CLEAR_FAULT: if (!estop_) {fault_ = false; fault_code_ = F_NONE;} break;
      case ModeRequest::HOME_ARM: if (!estop_) {homing_arm_ = true;} break;
      case ModeRequest::HOME_STEER: if (!estop_) {homing_steer_ = true;} break;
      default: break;
    }
    for (int i = 0; i < kNumAxes; ++i) {
      ax_[i].cmd = m.axis[i].cmd;
      if (m.axis[i].cmd == AxisCmd::TRACK) {ax_[i].q.push(m.t_exec_us, m.axis[i].ref, m.axis[i].ref_dot);} else {ax_[i].q.clear();}
    }
  }
  void set_estop(bool pressed)
  {
    if (pressed && !estop_) {
      enabled_ = false;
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

  // ---- 1 kHz control tick -------------------------------------------------------------------------------------------
  void tick(uint64_t now_us, double dt)
  {
    if (enabled_ && now_us > last_cmd_us_ + static_cast<uint64_t>(kWatchdog * 1e6)) {watchdog_ = true;}
    underrun_any_ = false;
    for (int i = 0; i < kNumAxes; ++i) {
      AxisCore & a = ax_[i]; const AxisConfig & c = kAxes[i];
      if (estop_ || (a.has_encoder() && !enabled_)) {a.lim.reset(a.measured_pos());}   // track the real joint while idle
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
    }
  }

  // ---- outputs ------------------------------------------------------------------------------------------------------
  StateMsg state(uint64_t now_us) const
  {
    StateMsg s; s.esp_time_us = now_us; s.echo_host_us = echo_host_; s.echo_rx_esp_us = echo_rx_;
    s.status = static_cast<uint16_t>((enabled_ ? ST_ENABLED : 0) | (estop_ ? ST_ESTOP : 0) | (watchdog_ ? ST_WATCHDOG : 0) |
      (fault_ ? ST_FAULT : 0) | (pos_valid_arm_ ? ST_POS_VALID_ARM : 0) | (pos_valid_steer_ ? ST_POS_VALID_STEER : 0) |
      ((homing_arm_ || homing_steer_) ? ST_HOMING : 0) | (underrun_any_ ? ST_QUEUE_UNDERRUN : 0));
    s.fault_code = fault_code_; s.clamp_count = clamp_count_; s.clamp_axes = clamp_axes_; clamp_axes_ = 0;
    int depth = 0; for (const auto & a : ax_) {depth = a.q.size() > depth ? a.q.size() : depth;}
    s.queue_depth = static_cast<uint8_t>(depth);
    for (int i = 0; i < kNumAxes; ++i) {
      const AxisCore & a = ax_[i];
      s.axis[i].steps = a.stepper() ? a.step_target() : 0; s.axis[i].counts = a.counts;
      s.axis[i].pos = static_cast<float>(a.measured_pos()); s.axis[i].vel = static_cast<float>(a.lim.v);
    }
    return s;
  }
  const AxisCore & axis(int i) const {return ax_[i];}
  bool enabled() const {return enabled_;}
  bool estop() const {return estop_;}
  bool homing_arm() const {return homing_arm_;}
  bool homing_steer() const {return homing_steer_;}
  bool valid(int i) const {return i == STEER_NUT ? pos_valid_steer_ : (i <= ELBOW ? pos_valid_arm_ : true);}
  // Homing finished for the arm group or the steering nut (real firmware: switch edge + step-phase snap).
  void homed_arm(const double pos[3]) {for (int i = 0; i <= ELBOW; ++i) {ax_[i].init(kAxes[i], pos[i]);} pos_valid_arm_ = true; homing_arm_ = false;}
  void homed_steer(double pos) {ax_[STEER_NUT].init(kAxes[STEER_NUT], pos); pos_valid_steer_ = true; homing_steer_ = false;}

private:
  void invalidate(int i) {if (i == STEER_NUT) {pos_valid_steer_ = false;} else if (i <= ELBOW) {pos_valid_arm_ = false;}}
  // Closed loop on the encoder: a slip loses whole electrical cycles (4 full steps); shift the step bookkeeping by
  // them so the follower re-issues the lost steps. Too large a slip is a fault: hold where the joint really is.
  void check_step_loss(int i)
  {
    AxisCore & a = ax_[i]; const double usteps_per_full = a.cfg->microsteps;
    const double err_full = (a.encoder_pos() - a.step_pos()) * a.cfg->steps_per_unit / usteps_per_full;
    if (std::fabs(err_full) > kStepLossFaultFullSteps) {
      fault_ = true; fault_code_ = static_cast<uint16_t>(F_STEP_LOSS_LIFT + i); invalidate(i);
      for (auto & b : ax_) {b.q.clear();}
      a.lim.reset(a.encoder_pos()); a.offset = 0;
    } else if (std::fabs(err_full) > kResyncBandFullSteps) {
      const long cycles = std::lround(err_full / 4.0);
      a.offset += static_cast<int64_t>(cycles) * 4 * a.cfg->microsteps; ++resync_count_;
    }
  }

  AxisCore ax_[kNumAxes];
  bool enabled_ = false, estop_ = false, watchdog_ = false, fault_ = false, homing_arm_ = false, homing_steer_ = false;
  bool pos_valid_arm_ = false, pos_valid_steer_ = false, underrun_any_ = false;
  uint16_t fault_code_ = F_NONE, clamp_count_ = 0, resync_count_ = 0;
  mutable uint8_t clamp_axes_ = 0;   // reset when a STATE is built
  uint64_t last_cmd_us_ = 0, echo_host_ = 0, echo_rx_ = 0;
};

}  // namespace gh_hw
