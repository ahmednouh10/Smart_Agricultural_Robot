// Fake ESP32: the portable FirmwareCore + the protocol, with an ideal plant. Byte-in / byte-out, so the Pi side
// cannot tell it from the real board. Used in-process (transport:=fake), behind a pty (fake_esp32_pty) and in tests.
// Plant: steppers turn exactly as stepped plus an injectable slip; servos and the drive follow the planned motion;
// encoders read the plant. It does NOT model dynamics, load, backlash or the servo response (roadmap step 3: MuJoCo).
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

#include "greenhouse_robot_hardware/firmware_core.hpp"
#include "greenhouse_robot_hardware/protocol.hpp"

namespace gh_hw
{

class FakeEsp32
{
public:
  static constexpr uint32_t kFirmwareVersion = 0x00010000;   // "fake 1.0"
  explicit FakeEsp32(int64_t clock_offset_us = 1234567, bool start_homed = true, uint8_t board = BOARD_ALL) : core_(board), off_(clock_offset_us)
  {
    if (start_homed) {
      const double home[3] = {0.0, 0.0, 0.0}; core_.homed_arm(home); core_.homed_steer(0.0);
    }
  }
  uint64_t esp_now(uint64_t host_now_us) const {return static_cast<uint64_t>(static_cast<int64_t>(host_now_us) + off_);}

  // bytes from the Pi
  void receive(const uint8_t * d, size_t n, uint64_t host_now_us)
  {
    advance(host_now_us);
    split_.feed(d, n, [&](const uint8_t * f, size_t k) {
      Packet p; if (!decode_frame(f, k, pkt_, p)) {++bad_frames_; return;}
      const uint64_t now = esp_now(host_now_us);
      HelloMsg h; CommandMsg c;
      if (parse(p, h)) {
        HelloAckMsg a; a.firmware_version = kFirmwareVersion; a.esp_time_us = now; a.board = core_.board();
        if (h.protocol_version != kProtocolVersion || h.config_hash != kConfigHash) {a.config_hash = 0;}   // refuse
        emit(a);
      } else if (parse(p, c)) {
        core_.on_command(c, now);
      } else {++bad_frames_;}
    });
  }
  // advance the firmware to host_now_us (1 kHz ticks, STATE every 1/kRateHz); returns the bytes for the Pi
  size_t poll(uint64_t host_now_us, uint8_t * out, size_t cap)
  {
    advance(host_now_us);
    const size_t k = out_n_ < cap ? out_n_ : cap;
    std::memcpy(out, out_, k); std::memmove(out_, out_ + k, out_n_ - k); out_n_ -= k;
    return k;
  }
  // servo plant: the joint rests this far below the pulse target (load droop) [rad]
  void set_servo_sag(int axis, double rad) {sag_[axis] = rad;}
  // the board loses power and boots again: new firmware state, its clock restarts near zero
  void reboot(uint64_t host_now_us)
  {
    const uint8_t b = core_.board(); core_ = FirmwareCore(b); off_ = 1000 - static_cast<int64_t>(host_now_us); t_ = 0; next_state_ = 0; out_n_ = 0;
  }
  void inject_slip(int axis, double full_steps) {slip_[axis] += full_steps * kAxes[axis].microsteps;}
  void kingpins_answer(bool on) {kingpins_ = on;}                       // test: the steering encoders stop answering
  void kingpin_offset(int k, double rad) {kp_offset_[k] = rad;}         // test: a slipped encoder / bent tie rod on one wheel
  // Freeze the rotor of a stepper (blocked mechanically): the field runs on, the encoder stays. On release the rotor falls to the
  // nearest stable point of the field (a whole number of electrical cycles behind it), as in a real slip.
  void block(int axis, bool on)
  {
    const AxisCore & a = core_.axis(axis); const double spu = kAxes[axis].steps_per_unit;
    if (on && !blocked_[axis]) {frozen_[axis] = a.stepper() ? (a.step_target() + slip_[axis]) / spu : a.servo_target() - sag_[axis]; blocked_[axis] = true;}
    if (!on && !a.stepper()) {blocked_[axis] = false;}
    if (!on && blocked_[axis]) {
      const double cycle = 4.0 * kAxes[axis].microsteps;
      slip_[axis] = std::round((frozen_[axis] * spu - a.step_target()) / cycle) * cycle; blocked_[axis] = false;
    }
  }
  // someone puts the joint at this angle and holds it there until block(axis, false)
  void place(int axis, double pos) {frozen_[axis] = pos; blocked_[axis] = true;}
  void set_estop(bool p) {core_.set_estop(p);}
  const FirmwareCore & core() const {return core_;}
  uint32_t bad_frames() const {return bad_frames_;}

  bool kingpins_ = true; double kp_offset_[2] = {0.0, 0.0};
private:
  void advance(uint64_t host_now_us)
  {
    const uint64_t now = esp_now(host_now_us);
    if (t_ == 0) {t_ = now; next_state_ = now;}
    while (t_ + 1000 <= now) {
      t_ += 1000;
      plant();
      core_.set_imu({0.0, 0.0, 0.0}, {0.0, 0.0, 9.81});   // a robot standing level
      core_.tick(t_, 1e-3);
      homing();
      if (t_ >= next_state_) {
        StateMsg st = core_.state(t_);
        for (int k = 0; k < 2 && core_.owns(DRIVE); ++k) {st.wheel_counts[k] = st.axis[DRIVE].counts; st.wheel_vel[k] = st.axis[DRIVE].vel;}   // no turn split
        st.battery_v = core_.owns(DRIVE) ? 12.6f : 0.f;
        emit(st); next_state_ += static_cast<uint64_t>(1e6 / kRateHz);
      }
    }
  }
  // The homing routine: homing = true for kHomingTicks, then the position is valid. An E-stop, HOLD or fault ends it without a position.
  void homing()
  {
    home_ticks_[0] = core_.homing_arm() ? home_ticks_[0] + 1 : 0; home_ticks_[1] = core_.homing_steer() ? home_ticks_[1] + 1 : 0;
    if (home_ticks_[0] >= kHomingTicks) {const double home[3] = {kAxes[0].lower, 0.0, 0.0}; core_.homed_arm(home);}
    if (home_ticks_[1] >= kHomingTicks) {core_.homed_steer(0.0);}
  }
  void plant()   // encoders read the ideal plant (rotor = emitted steps + slip)
  {
    for (int i = 0; i < kNumAxes; ++i) {
      const AxisCore & a = core_.axis(i); const AxisConfig & c = kAxes[i];
      if (c.counts_per_unit <= 0) {continue;}
      double pos = a.stepper() ? (a.step_target() + slip_[i]) / c.steps_per_unit : a.servo_with_encoder() ? a.servo_target() - sag_[i] : a.lim.p;
      if (blocked_[i]) {pos = frozen_[i];}
      core_.set_encoder(i, static_cast<int32_t>(std::lround(pos * c.counts_per_unit)));
    }
    if (kHasKingpinEncoders && core_.owns(STEER_NUT) && kingpins_) {   // the two steering-angle encoders see the kingpins of the ideal linkage
      const AxisCore & n = core_.axis(STEER_NUT); const double nut = (n.step_target() + slip_[STEER_NUT]) / kAxes[STEER_NUT].steps_per_unit;
      core_.set_kingpins(FirmwareCore::kingpin_counts(0, right_from_nut(nut) + kp_offset_[0]), FirmwareCore::kingpin_counts(1, left_from_nut(nut) + kp_offset_[1]), true, t_);
    }
  }
  template<typename M> void emit(const M & m)
  {
    uint8_t f[kMaxFrame]; const size_t k = encode_frame(m, seq_++, f);
    if (k && out_n_ + k <= sizeof(out_)) {std::memcpy(out_ + out_n_, f, k); out_n_ += k;}
  }

  FirmwareCore core_; FrameSplitter split_; uint8_t pkt_[kMaxPacket];
  uint8_t out_[16 * kMaxFrame]; size_t out_n_ = 0;
  int64_t off_; uint64_t t_ = 0, next_state_ = 0; uint16_t seq_ = 0; uint32_t bad_frames_ = 0;
  static constexpr int kHomingTicks = 300; int home_ticks_[2] = {0, 0};   // ms, simulated: the real sweep takes seconds
  double slip_[kNumAxes] = {}, sag_[kNumAxes] = {}, frozen_[kNumAxes] = {}; bool blocked_[kNumAxes] = {};
};

}  // namespace gh_hw
