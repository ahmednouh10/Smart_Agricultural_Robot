// Pi <-> ESP32 serial protocol, version gh_hw::kProtocolVersion (PROTOCOL.md is the normative description).
// Portable C++17: no heap, no STL containers, no ROS. Compiled into the Pi SystemInterface, the fake ESP32 and the
// ESP32 firmware, so both ends share one encoder/decoder.
//
// Wire format: COBS(packet) 0x00, packet = type u8 | seq u16 | payload | crc16 u16 (CRC-16/CCITT-FALSE over
// type..payload). All multi-byte fields little-endian; floats IEEE-754 binary32.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "greenhouse_robot_hardware/hw_config.hpp"

namespace gh_hw
{

// ------------------------------------------------------------------ framing primitives
inline uint16_t crc16_ccitt(const uint8_t * d, size_t n, uint16_t crc = 0xFFFF)
{
  for (size_t i = 0; i < n; ++i) {
    crc ^= static_cast<uint16_t>(d[i]) << 8;
    for (int b = 0; b < 8; ++b) {crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);}
  }
  return crc;
}

// COBS encode n bytes into out (capacity >= n + n/254 + 2); appends the 0x00 delimiter. Returns bytes written.
inline size_t cobs_encode(const uint8_t * in, size_t n, uint8_t * out)
{
  size_t code_i = 0, o = 1; uint8_t code = 1;
  for (size_t i = 0; i < n; ++i) {
    if (in[i] == 0) {out[code_i] = code; code_i = o++; code = 1; continue;}
    out[o++] = in[i]; ++code;
    if (code == 0xFF) {out[code_i] = code; code_i = o++; code = 1;}
  }
  out[code_i] = code; out[o++] = 0x00;
  return o;
}

// COBS decode one frame (without its 0x00 delimiter) into out (capacity cap). Returns decoded length, or 0 on a malformed or too long frame.
inline size_t cobs_decode(const uint8_t * in, size_t n, uint8_t * out, size_t cap)
{
  size_t i = 0, o = 0;
  while (i < n) {
    uint8_t code = in[i++];
    if (code == 0 || i + code - 1 > n || o + code > cap + 1) {return 0;}   // line noise can be longer than any real packet
    for (uint8_t k = 1; k < code; ++k) {out[o++] = in[i++];}
    if (code != 0xFF && i < n) {if (o >= cap) {return 0;} out[o++] = 0;}
  }
  return o;
}

// little-endian writer / reader over a fixed buffer (no exceptions: ok() turns false on overflow)
struct Writer
{
  uint8_t * b; size_t cap, n = 0; bool good = true;
  Writer(uint8_t * buf, size_t c) : b(buf), cap(c) {}
  void raw(const void * p, size_t k) {if (n + k > cap) {good = false; return;} std::memcpy(b + n, p, k); n += k;}
  template<typename T> void put(T v)
  {
    uint8_t t[sizeof(T)]; std::memcpy(t, &v, sizeof(T));   // host is little-endian on the Pi and the ESP32 (checked below)
    raw(t, sizeof(T));
  }
};
struct Reader
{
  const uint8_t * b; size_t n, i = 0; bool good = true;
  Reader(const uint8_t * buf, size_t len) : b(buf), n(len) {}
  template<typename T> T get()
  {
    T v{}; if (i + sizeof(T) > n) {good = false; return v;}
    std::memcpy(&v, b + i, sizeof(T)); i += sizeof(T); return v;
  }
};
static_assert(sizeof(float) == 4, "binary32 floats required");

// ------------------------------------------------------------------ messages
enum class MsgType : uint8_t { HELLO = 0x01, COMMAND = 0x02, HELLO_ACK = 0x81, STATE = 0x82 };

// Requests that change the firmware's global mode (edge-triggered: send once, the firmware latches).
enum class ModeRequest : uint8_t { NONE = 0, ENABLE = 1, HOLD = 2, HOME_ARM = 3, HOME_STEER = 4, CLEAR_FAULT = 5 };
// Per-axis command: TRACK follows the setpoint stream; the others ignore it.
enum class AxisCmd : uint8_t { TRACK = 0, HOLD = 1, COAST = 2, BRAKE = 3 };

// status bits (StateMsg::status)
enum StatusBit : uint16_t
{
  ST_ENABLED = 1u << 0, ST_ESTOP = 1u << 1, ST_WATCHDOG = 1u << 2, ST_FAULT = 1u << 3,
  ST_POS_VALID_ARM = 1u << 4, ST_POS_VALID_STEER = 1u << 5, ST_HOMING = 1u << 6, ST_QUEUE_UNDERRUN = 1u << 7,
  ST_KINGPIN_OK = 1u << 8,   // both steering-angle encoders gave a valid reading recently (protocol 3)
};
// fault codes (StateMsg::fault_code; 0 = none)
enum FaultCode : uint16_t
{
  F_NONE = 0, F_STEP_LOSS_LIFT = 1, F_STEP_LOSS_SHOULDER = 2, F_STEP_LOSS_ELBOW = 3, F_LIMIT_SWITCH = 10,
  F_STEER_SOFT_LIMIT = 11, F_SERVO_TRACKING = 12, F_STEER_MISMATCH = 13, F_STEER_ENCODER_LOST = 14,   // 4 = step loss of the steering nut (F_STEP_LOSS_LIFT + axis)
  F_CONFIG_MISMATCH = 20, F_LINK_TIMEOUT = 21,
};

// board: the id the Pi expects on this port (HELLO) / the id of the board that answers (HELLO_ACK, STATE)
struct HelloMsg {uint16_t protocol_version = kProtocolVersion; uint32_t config_hash = kConfigHash; uint64_t host_time_us = 0; uint8_t board = BOARD_ALL;};
struct HelloAckMsg
{
  uint16_t protocol_version = kProtocolVersion; uint32_t config_hash = kConfigHash; uint32_t firmware_version = 0;
  uint64_t esp_time_us = 0; uint8_t board = BOARD_ALL;
};

struct AxisSetpoint {float ref = 0.f; float ref_dot = 0.f; AxisCmd cmd = AxisCmd::HOLD;};
struct CommandMsg
{
  uint64_t host_time_us = 0;     // host clock when sent (echoed back for the clock-offset estimate)
  uint64_t t_exec_us = 0;        // ESP32 clock time at which the setpoints apply (= now + lead time)
  ModeRequest mode = ModeRequest::NONE;
  uint8_t outputs = 0;           // reserved: valves / pump bits (spraying, roadmap item 7)
  AxisSetpoint axis[kNumAxes];
};

struct AxisState
{
  int32_t steps = 0;    // executed microsteps (steppers)
  int32_t counts = 0;   // encoder counts (0 without encoder)
  float pos = 0.f;      // best position estimate in axis units (encoder if present, else executed steps / servo model)
  float vel = 0.f;      // axis units / s
};
struct StateMsg
{
  uint64_t esp_time_us = 0;      // ESP32 clock when this frame was built
  uint64_t echo_host_us = 0;     // host_time_us of the last COMMAND received
  uint64_t echo_rx_esp_us = 0;   // ESP32 clock when that COMMAND arrived
  uint16_t status = 0, fault_code = 0, clamp_count = 0, switches = 0;
  uint8_t queue_depth = 0;
  uint8_t clamp_axes = 0;        // bit i: axis i was clamped since the previous STATE (diagnostics)
  AxisState axis[kNumAxes];
  int32_t wheel_counts[2] = {0, 0};   // rear right, rear left
  float wheel_vel[2] = {0.f, 0.f};    // rad/s
  float gyro[3] = {0.f, 0.f, 0.f};    // rad/s (IMU on the ESP32 clock)
  float accel[3] = {0.f, 0.f, 0.f};   // m/s^2
  float drive_duty = 0.f, battery_v = 0.f;
  int32_t kingpin_counts[2] = {0, 0};   // raw steering-angle encoder counts, right, left (protocol 3; 0 without encoders)
  uint8_t board = BOARD_ALL;     // sender; the fields of axes it does not own are 0
};

constexpr size_t kMaxPacket = 512;
constexpr size_t kMaxFrame = kMaxPacket + kMaxPacket / 254 + 2;

// ------------------------------------------------------------------ (de)serialisation
inline void put_body(Writer & w, const HelloMsg & m) {w.put(m.protocol_version); w.put(m.config_hash); w.put(m.host_time_us); w.put(m.board);}
inline void put_body(Writer & w, const HelloAckMsg & m)
{
  w.put(m.protocol_version); w.put(m.config_hash); w.put(m.firmware_version); w.put(m.esp_time_us); w.put(m.board);
}
inline void put_body(Writer & w, const CommandMsg & m)
{
  w.put(m.host_time_us); w.put(m.t_exec_us); w.put(static_cast<uint8_t>(m.mode)); w.put(m.outputs);
  for (const auto & a : m.axis) {w.put(a.ref); w.put(a.ref_dot); w.put(static_cast<uint8_t>(a.cmd));}
}
inline void put_body(Writer & w, const StateMsg & m)
{
  w.put(m.esp_time_us); w.put(m.echo_host_us); w.put(m.echo_rx_esp_us);
  w.put(m.status); w.put(m.fault_code); w.put(m.clamp_count); w.put(m.switches); w.put(m.queue_depth); w.put(m.clamp_axes);
  for (const auto & a : m.axis) {w.put(a.steps); w.put(a.counts); w.put(a.pos); w.put(a.vel);}
  for (int k = 0; k < 2; ++k) {w.put(m.wheel_counts[k]);}
  for (int k = 0; k < 2; ++k) {w.put(m.wheel_vel[k]);}
  for (int k = 0; k < 3; ++k) {w.put(m.gyro[k]);}
  for (int k = 0; k < 3; ++k) {w.put(m.accel[k]);}
  w.put(m.drive_duty); w.put(m.battery_v); w.put(m.kingpin_counts[0]); w.put(m.kingpin_counts[1]); w.put(m.board);
}
inline bool get_body(Reader & r, HelloMsg & m)
{
  m.protocol_version = r.get<uint16_t>(); m.config_hash = r.get<uint32_t>(); m.host_time_us = r.get<uint64_t>(); m.board = r.get<uint8_t>(); return r.good;
}
inline bool get_body(Reader & r, HelloAckMsg & m)
{
  m.protocol_version = r.get<uint16_t>(); m.config_hash = r.get<uint32_t>(); m.firmware_version = r.get<uint32_t>();
  m.esp_time_us = r.get<uint64_t>(); m.board = r.get<uint8_t>(); return r.good;
}
inline bool get_body(Reader & r, CommandMsg & m)
{
  m.host_time_us = r.get<uint64_t>(); m.t_exec_us = r.get<uint64_t>();
  m.mode = static_cast<ModeRequest>(r.get<uint8_t>()); m.outputs = r.get<uint8_t>();
  for (auto & a : m.axis) {a.ref = r.get<float>(); a.ref_dot = r.get<float>(); a.cmd = static_cast<AxisCmd>(r.get<uint8_t>());}
  return r.good;
}
inline bool get_body(Reader & r, StateMsg & m)
{
  m.esp_time_us = r.get<uint64_t>(); m.echo_host_us = r.get<uint64_t>(); m.echo_rx_esp_us = r.get<uint64_t>();
  m.status = r.get<uint16_t>(); m.fault_code = r.get<uint16_t>(); m.clamp_count = r.get<uint16_t>();
  m.switches = r.get<uint16_t>(); m.queue_depth = r.get<uint8_t>(); m.clamp_axes = r.get<uint8_t>();
  for (auto & a : m.axis) {a.steps = r.get<int32_t>(); a.counts = r.get<int32_t>(); a.pos = r.get<float>(); a.vel = r.get<float>();}
  for (int k = 0; k < 2; ++k) {m.wheel_counts[k] = r.get<int32_t>();}
  for (int k = 0; k < 2; ++k) {m.wheel_vel[k] = r.get<float>();}
  for (int k = 0; k < 3; ++k) {m.gyro[k] = r.get<float>();}
  for (int k = 0; k < 3; ++k) {m.accel[k] = r.get<float>();}
  m.drive_duty = r.get<float>(); m.battery_v = r.get<float>(); m.kingpin_counts[0] = r.get<int32_t>(); m.kingpin_counts[1] = r.get<int32_t>(); m.board = r.get<uint8_t>();
  return r.good;
}

template<typename M> constexpr MsgType type_of();
template<> constexpr MsgType type_of<HelloMsg>() {return MsgType::HELLO;}
template<> constexpr MsgType type_of<HelloAckMsg>() {return MsgType::HELLO_ACK;}
template<> constexpr MsgType type_of<CommandMsg>() {return MsgType::COMMAND;}
template<> constexpr MsgType type_of<StateMsg>() {return MsgType::STATE;}

// Encode message m with sequence number seq into a COBS frame (with delimiter). Returns frame length, 0 on overflow.
template<typename M>
size_t encode_frame(const M & m, uint16_t seq, uint8_t * frame /* kMaxFrame */)
{
  uint8_t pkt[kMaxPacket]; Writer w(pkt, sizeof(pkt));
  w.put(static_cast<uint8_t>(type_of<M>())); w.put(seq); put_body(w, m);
  const uint16_t crc = crc16_ccitt(pkt, w.n); w.put(crc);
  if (!w.good) {return 0;}
  return cobs_encode(pkt, w.n, frame);
}

// A decoded packet: type, seq and a view of the payload inside the caller's buffer.
struct Packet {MsgType type; uint16_t seq; const uint8_t * payload; size_t len;};

// Decode one COBS frame (delimiter stripped) into buf (capacity kMaxPacket). False on bad COBS / CRC / length.
inline bool decode_frame(const uint8_t * frame, size_t n, uint8_t * buf, Packet & p)
{
  if (n == 0 || n > kMaxFrame) {return false;}
  const size_t k = cobs_decode(frame, n, buf, kMaxPacket);
  if (k < 5) {return false;}
  uint16_t crc; std::memcpy(&crc, buf + k - 2, 2);
  if (crc != crc16_ccitt(buf, k - 2)) {return false;}
  p.type = static_cast<MsgType>(buf[0]); std::memcpy(&p.seq, buf + 1, 2); p.payload = buf + 3; p.len = k - 5;
  return true;
}

template<typename M>
bool parse(const Packet & p, M & m)
{
  if (p.type != type_of<M>()) {return false;}
  Reader r(p.payload, p.len); return get_body(r, m) && r.i == r.n;   // exact length: catches layout mismatches
}

// Streaming splitter: feed bytes, get complete frames (delimiter removed) through a callback.
class FrameSplitter
{
public:
  template<typename F> void feed(const uint8_t * d, size_t n, F && on_frame)
  {
    for (size_t i = 0; i < n; ++i) {
      if (d[i] == 0x00) {
        if (len_ > 0 && !overflow_) {on_frame(buf_, len_);}
        len_ = 0; overflow_ = false;
      } else if (len_ < sizeof(buf_)) {buf_[len_++] = d[i];} else {overflow_ = true;}
    }
  }
private:
  uint8_t buf_[kMaxFrame]; size_t len_ = 0; bool overflow_ = false;
};

}  // namespace gh_hw
