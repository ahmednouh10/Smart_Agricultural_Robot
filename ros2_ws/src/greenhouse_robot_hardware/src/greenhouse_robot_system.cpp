#include "greenhouse_robot_hardware/greenhouse_robot_system.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <limits>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace greenhouse_robot_hardware
{

namespace hi = hardware_interface;
using gh_hw::AxisCmd;
using gh_hw::ModeRequest;

static const std::map<std::string, std::pair<int, int>> kJointMap = {   // name -> (role, axis)
  {"lift_joint", {0, gh_hw::LIFT}}, {"shoulder_joint", {0, gh_hw::SHOULDER}}, {"elbow_joint", {0, gh_hw::ELBOW}},
  {"wrist_pitch_joint", {1, gh_hw::WRIST_PITCH}}, {"right_blade_joint", {1, gh_hw::SHEAR}},
  {"front_left_steering_joint", {3, gh_hw::STEER_NUT}}, {"front_right_steering_joint", {4, gh_hw::STEER_NUT}},
  {"rear_right_wheel_joint", {5, gh_hw::DRIVE}}, {"rear_left_wheel_joint", {6, gh_hw::DRIVE}},
  {"front_right_wheel_joint", {7, -1}}, {"front_left_wheel_joint", {7, -1}},
};

static std::string param(const hi::HardwareInfo & info, const std::string & k, const std::string & dflt)
{
  auto it = info.hardware_parameters.find(k); return it == info.hardware_parameters.end() ? dflt : it->second;
}

CallbackReturn GreenhouseRobotSystem::on_init(const hi::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  try {
    transport_kind_ = param(info, "transport", "serial"); 
    for (int b = 0; b < gh_hw::kNumBoards; ++b) {
      Link & l = link_[b]; l.board = static_cast<uint8_t>(b); l.name = gh_hw::kBoardName[b]; l.port = param(info, std::string("port_") + l.name, gh_hw::kNumBoards == 1 ? std::string("/dev/esp32") : std::string("/dev/esp32_") + l.name);
    }
    baud_ = static_cast<uint32_t>(std::stoul(param(info, "baud", std::to_string(gh_hw::kBaud))));
    lead_time_ = std::stod(param(info, "lead_time", std::to_string(gh_hw::kLeadTime)));
    link_timeout_ = std::stod(param(info, "link_timeout", std::to_string(gh_hw::kWatchdog)));
    nut_zero_ = std::stod(param(info, "steer_nut_zero_offset", "0.0"));
    fake_homed_ = param(info, "fake_start_homed", "true") == "true";
  } catch (const std::exception & e) {
    RCLCPP_FATAL(log_, "bad <hardware> parameter: %s", e.what()); return CallbackReturn::ERROR;
  }
  if (transport_kind_ != "serial" && transport_kind_ != "fake") {
    RCLCPP_FATAL(log_, "transport must be serial or fake, got '%s'", transport_kind_.c_str()); return CallbackReturn::ERROR;
  }
  if (transport_kind_ == "serial" && gh_hw::kNumBoards > 1 && link_[0].port == link_[gh_hw::kNumBoards - 1].port) {
    RCLCPP_FATAL(log_, "two boards on the same port '%s': each ESP32 needs its own port", link_[0].port.c_str()); return CallbackReturn::ERROR;
  }
  if (lead_time_ * gh_hw::kRateHz < 2.0) {RCLCPP_WARN(log_, "lead_time %.3f s covers < 2 command periods", lead_time_);}

  for (const auto & j : info_.joints) {
    Joint J; J.name = j.name;
    auto mim = j.parameters.find("mimic");
    if (mim != j.parameters.end()) {
      J.role = Role::MIMIC; J.mimic = mim->second;
      auto mu = j.parameters.find("multiplier"); if (mu != j.parameters.end()) {J.mult = std::stod(mu->second);}
    } else {
      auto it = kJointMap.find(j.name);
      if (it == kJointMap.end()) {RCLCPP_FATAL(log_, "joint '%s' is not an ESP32 axis", j.name.c_str()); return CallbackReturn::ERROR;}
      J.role = static_cast<Role>(it->second.first); J.axis = it->second.second;
    }
    for (const auto & ci : j.command_interfaces) {
      const bool ok = (ci.name == hi::HW_IF_POSITION && (J.role == Role::STEPPER || J.role == Role::SERVO || J.role == Role::KINGPIN_L ||
        J.role == Role::KINGPIN_R)) || (ci.name == hi::HW_IF_VELOCITY && (J.role == Role::STEPPER || J.role == Role::SERVO || J.role == Role::REAR_L ||
        J.role == Role::REAR_R));
      if (!ok) {RCLCPP_FATAL(log_, "joint '%s': command interface '%s' not supported", j.name.c_str(), ci.name.c_str()); return CallbackReturn::ERROR;}
    }
    joints_.push_back(J);
  }
  for (auto & J : joints_) {
    if (J.role != Role::MIMIC) {continue;}
    for (size_t k = 0; k < joints_.size(); ++k) {if (joints_[k].name == J.mimic) {J.master = static_cast<int>(k);}}
    if (J.master < 0) {RCLCPP_FATAL(log_, "mimic joint '%s' of unknown '%s'", J.name.c_str(), J.mimic.c_str()); return CallbackReturn::ERROR;}
  }
  for (const auto & g : info_.sensors) {   // orientation is not measured and stays NaN (REP 145)
    for (const auto & s : g.state_interfaces) {sensor_state_[g.name + "/" + s.name] = std::numeric_limits<double>::quiet_NaN();}
  }
  for (const auto & g : info_.gpios) {
    for (const auto & s : g.state_interfaces) {gpio_state_[g.name + "/" + s.name] = 0.0;}
    for (const auto & c : g.command_interfaces) {gpio_cmd_[g.name + "/" + c.name] = 0.0;}
  }
  RCLCPP_INFO(log_, "%zu joints, transport %s%s, protocol %u, config 0x%08X, lead %.0f ms", joints_.size(), transport_kind_.c_str(),
    transport_kind_ == "serial" ? (" " + ports_text() + " @" + std::to_string(baud_)).c_str() : (" (" + std::to_string(gh_hw::kNumBoards) + " fake board(s))").c_str(), gh_hw::kProtocolVersion, gh_hw::kConfigHash,
    lead_time_ * 1e3);
  return CallbackReturn::SUCCESS;
}

std::vector<hi::StateInterface> GreenhouseRobotSystem::export_state_interfaces()
{
  std::vector<hi::StateInterface> out;
  for (size_t k = 0; k < joints_.size(); ++k) {
    for (const auto & si : info_.joints[k].state_interfaces) {
      double * p = si.name == hi::HW_IF_POSITION ? &joints_[k].pos : si.name == hi::HW_IF_VELOCITY ? &joints_[k].vel :
        si.name == hi::HW_IF_EFFORT ? &joints_[k].eff : nullptr;   // effort: not measured on this robot, stays 0
      if (p) {out.emplace_back(joints_[k].name, si.name, p);}
    }
  }
  for (const auto & g : info_.sensors) {
    for (const auto & s : g.state_interfaces) {out.emplace_back(g.name, s.name, &sensor_state_[g.name + "/" + s.name]);}
  }
  for (const auto & g : info_.gpios) {
    for (const auto & s : g.state_interfaces) {out.emplace_back(g.name, s.name, &gpio_state_[g.name + "/" + s.name]);}
  }
  return out;
}

std::vector<hi::CommandInterface> GreenhouseRobotSystem::export_command_interfaces()
{
  std::vector<hi::CommandInterface> out;
  for (size_t k = 0; k < joints_.size(); ++k) {
    for (const auto & ci : info_.joints[k].command_interfaces) {
      out.emplace_back(joints_[k].name, ci.name, ci.name == hi::HW_IF_POSITION ? &joints_[k].cmd_pos : &joints_[k].cmd_vel);
    }
  }
  for (const auto & g : info_.gpios) {
    for (const auto & c : g.command_interfaces) {out.emplace_back(g.name, c.name, &gpio_cmd_[g.name + "/" + c.name]);}
  }
  return out;
}

void GreenhouseRobotSystem::throttled(const char * key, const std::string & msg, bool error)
{
  const uint64_t now = host_now_us(); uint64_t & last = last_log_us_[key];
  if (now - last < 1000000) {return;}
  last = now;
  if (error) {RCLCPP_ERROR(log_, "%s", msg.c_str());} else {RCLCPP_WARN(log_, "%s", msg.c_str());}
}

int GreenhouseRobotSystem::find(Role r) const
{
  for (size_t k = 0; k < joints_.size(); ++k) {if (joints_[k].role == r) {return static_cast<int>(k);}}
  return -1;
}

void GreenhouseRobotSystem::poll_link(Link & l)
{
  uint8_t buf[4096], pkt[gh_hw::kMaxPacket];
  for (int it = 0; it < 64; ++it) {
    const size_t n = l.transport->read(buf, sizeof(buf));
    if (n == 0) {break;}
    const uint64_t t4 = host_now_us();
    l.split.feed(buf, n, [&](const uint8_t * f, size_t k) {
      gh_hw::Packet p;
      if (!gh_hw::decode_frame(f, k, pkt, p)) {throttled(l.name, std::string("dropped a corrupt frame from the ") + l.name + " ESP32", false); return;}
      gh_hw::StateMsg s; gh_hw::HelloAckMsg a;
      if (gh_hw::parse(p, s)) {
        if (s.board != l.board) {throttled("board", std::string("STATE of another board on the ") + l.name + " port"); return;}
        if (l.have_state && s.esp_time_us < l.st.esp_time_us) {l.rebooted = true;}   // its clock went back: the board restarted
        l.st = s; l.have_state = true; l.st_host_us = t4;
        l.sync.add(s.echo_host_us, s.echo_rx_esp_us, s.esp_time_us, t4);
      } else if (gh_hw::parse(p, a)) {l.ack = a; l.have_ack = true;}
    });
  }
}

void GreenhouseRobotSystem::merge_states()
{
  for (int i = 0; i < gh_hw::kNumAxes; ++i) {st_.axis[i] = link_[gh_hw::kAxisBoard[i]].st.axis[i];}
  const gh_hw::StateMsg & drive = link_[gh_hw::kAxisBoard[gh_hw::DRIVE]].st;
  for (int k = 0; k < 2; ++k) {st_.wheel_counts[k] = drive.wheel_counts[k]; st_.wheel_vel[k] = drive.wheel_vel[k];}
  const gh_hw::StateMsg & base = link_[kSensorBoard].st;           // IMU and battery: wired to the board that runs the drive
  for (int k = 0; k < 3; ++k) {st_.gyro[k] = base.gyro[k]; st_.accel[k] = base.accel[k];}
  st_.drive_duty = drive.drive_duty; st_.battery_v = base.battery_v;
  const gh_hw::StateMsg & steer = link_[gh_hw::kAxisBoard[gh_hw::STEER_NUT]].st;   // steering-angle encoders sit on the board of the steering
  st_.kingpin_counts[0] = steer.kingpin_counts[0]; st_.kingpin_counts[1] = steer.kingpin_counts[1];
  uint16_t any = 0, all = 0xFFFF; st_.fault_code = 0; st_.clamp_count = 0; st_.clamp_axes = 0; st_.queue_depth = 0;
  for (const Link & l : link_) {
    any |= l.st.status; all &= l.st.status;
    if (st_.fault_code == 0) {st_.fault_code = l.st.fault_code;}
    st_.clamp_count = static_cast<uint16_t>(st_.clamp_count + l.st.clamp_count); st_.clamp_axes |= l.st.clamp_axes;
    st_.queue_depth = std::max(st_.queue_depth, l.st.queue_depth);
  }
  // enabled only if both are; position_valid comes from the one board that homes that group (the other never sets it); the rest: any
  st_.status = static_cast<uint16_t>((any & ~gh_hw::ST_ENABLED) | (all & gh_hw::ST_ENABLED));
}

// A repeated old sample would look like a fresh one to the broadcaster (it stamps with the current time), so after 2.5 missed frames the values are NaN.
void GreenhouseRobotSystem::update_imu(uint64_t now)
{
  const Link & l = link_[kSensorBoard]; const bool ok = l.have_state && now - l.st_host_us <= static_cast<uint64_t>(2.5e6 / gh_hw::kRateHz);
  static const char * ax[3] = {"x", "y", "z"}; constexpr double nan = std::numeric_limits<double>::quiet_NaN();
  for (int k = 0; k < 3; ++k) {
    auto put = [&](const char * q, double v) {auto it = sensor_state_.find(std::string("imu/") + q + ax[k]); if (it != sensor_state_.end()) {it->second = ok ? v : nan;}};
    put("angular_velocity.", l.st.gyro[k]); put("linear_acceleration.", l.st.accel[k]);
  }
}

bool GreenhouseRobotSystem::send_hold(Link & l)
{
  gh_hw::CommandMsg c; c.host_time_us = host_now_us(); c.mode = ModeRequest::HOLD;
  c.t_exec_us = static_cast<uint64_t>(static_cast<double>(c.host_time_us) + (active_ ? l.stamp_off : l.sync.offset_us()) + lead_time_ * 1e6);
  for (auto & a : c.axis) {a.cmd = AxisCmd::HOLD;}
  uint8_t f[gh_hw::kMaxFrame]; const size_t n = gh_hw::encode_frame(c, l.seq++, f);
  return n && l.transport->write(f, n);
}

// One board stopped, so the robot stops. E-stop and fault count at once; "only one is enabled" and "only one tripped its watchdog" count
// after kDifferUs, because the two STATE streams are not in phase (a Pi hiccup trips both watchdogs and both recover by themselves).
bool GreenhouseRobotSystem::stop_both(uint64_t now)
{
  for (const Link & l : link_) {if (l.has(gh_hw::ST_ESTOP) || l.has(gh_hw::ST_FAULT)) {return true;}}
  bool differ = false;                                                  // only with two boards: they disagree on watchdog / enabled
  for (const Link & l : link_) {differ |= l.has(gh_hw::ST_WATCHDOG) != link_[0].has(gh_hw::ST_WATCHDOG);}
  if (enable_frames_ == 0 && now - enable_us_ > kEnableGraceUs) {for (const Link & l : link_) {differ |= l.has(gh_hw::ST_ENABLED) != link_[0].has(gh_hw::ST_ENABLED);}}
  if (!differ) {differ_since_us_ = 0; return false;}
  if (differ_since_us_ == 0) {differ_since_us_ = now;}
  return now - differ_since_us_ >= kDifferUs;
}

CallbackReturn GreenhouseRobotSystem::on_configure(const rclcpp_lifecycle::State &)
{
  for (Link & l : link_) {
    // the two fake boards get clocks several seconds apart, as two real boards that booted at different times
    if (transport_kind_ == "fake") {l.transport = std::make_unique<FakeTransport>(1234567 + 6419754 * static_cast<int64_t>(l.board), fake_homed_, l.board);}
    else {l.transport = std::make_unique<SerialTransport>(l.port, baud_);}
    std::string err;
    if (!l.transport->open(err)) {RCLCPP_FATAL(log_, "%s ESP32: %s", l.name, err.c_str()); return CallbackReturn::ERROR;}
    l.have_ack = l.have_state = l.rebooted = false; l.sync.reset(); l.split = gh_hw::FrameSplitter();
  }
  // HELLO until HELLO_ACK (2 s), then wait for the first STATE frames (clock offset) of both boards
  // >= 30 round trips (~0.3 s) so the minimum-delay offset is good before the stamps start
  const uint64_t t0 = host_now_us(); uint64_t last_hello = 0;
  auto ready = [](const Link & l) {return l.have_ack && (l.ack.board != l.board || (l.have_state && l.sync.samples() >= 30));};
  while (host_now_us() - t0 < 2000000 && !std::all_of(link_.begin(), link_.end(), ready)) {
    const bool hello = host_now_us() - last_hello > 200000; if (hello) {last_hello = host_now_us();}
    for (Link & l : link_) {
      if (!l.have_ack && hello) {
        gh_hw::HelloMsg h; h.host_time_us = host_now_us(); h.board = l.board; uint8_t f[gh_hw::kMaxFrame];
        l.transport->write(f, gh_hw::encode_frame(h, l.seq++, f));
      }
      if (l.have_ack && l.ack.board == l.board) {send_hold(l);}   // HOLD frames: their echoes give the clock offset
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    for (Link & l : link_) {poll_link(l);}
  }
  for (const Link & l : link_) {
    if (!l.have_ack) {RCLCPP_FATAL(log_, "no HELLO_ACK from the %s ESP32 within 2 s", l.name); return CallbackReturn::ERROR;}
    if (l.ack.protocol_version != gh_hw::kProtocolVersion || l.ack.config_hash != gh_hw::kConfigHash) {
      RCLCPP_FATAL(log_, "%s ESP32: protocol %u / config 0x%08X, host protocol %u / config 0x%08X: regenerate hw_config.hpp and "
        "reflash BOTH boards from the same motors.yaml", l.name, l.ack.protocol_version, l.ack.config_hash, gh_hw::kProtocolVersion, gh_hw::kConfigHash);
      return CallbackReturn::ERROR;
    }
    if (l.ack.board != l.board) {
      RCLCPP_FATAL(log_, "the port of the '%s' ESP32 answers as board '%s': swap port_arm and port_base (or the USB cables)", l.name,
        l.ack.board < gh_hw::kNumBoards ? gh_hw::kBoardName[l.ack.board] : "unknown");
      return CallbackReturn::ERROR;
    }
    if (!l.have_state) {RCLCPP_FATAL(log_, "no STATE frames from the %s ESP32", l.name); return CallbackReturn::ERROR;}
    RCLCPP_INFO(log_, "%s ESP32: firmware 0x%08X, clock offset %.0f us, round trip %.0f us", l.name, l.ack.firmware_version,
      l.sync.offset_us(), l.sync.delay_us());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn GreenhouseRobotSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  for (Link & l : link_) {if (l.transport) {l.transport->close(); l.transport.reset();}}
  return CallbackReturn::SUCCESS;
}

CallbackReturn GreenhouseRobotSystem::on_activate(const rclcpp_lifecycle::State &)
{
  for (Link & l : link_) {
    poll_link(l);
    if (!fresh(l, host_now_us())) {RCLCPP_FATAL(log_, "no recent STATE from the %s ESP32", l.name); return CallbackReturn::ERROR;}
    l.stamp_off = l.sync.offset_us();
  }
  read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));
  for (auto & J : joints_) {                          // hold where we are: commands = states (no jump on activation)
    J.cmd_pos = J.pos; J.cmd_vel = 0.0; J.last_ref = J.pos;
  }
  restart_base();
  if (!(st_.status & gh_hw::ST_POS_VALID_ARM)) {RCLCPP_WARN(log_, "arm position not valid: request homing (gpio mode_request = 3)");}
  if (!(st_.status & gh_hw::ST_POS_VALID_STEER)) {RCLCPP_WARN(log_, "steering position not valid: request homing (gpio mode_request = 4)");}
  arm_free_ = shear_free_ = false; enable_frames_ = after_error_ ? 0 : 5; active_ = true; last_cycle_us_ = 0; differ_since_us_ = 0;
  for (auto & [k, v] : gpio_cmd_) {if (k.size() >= 12 && k.compare(k.size() - 12, 12, "mode_request") == 0) {v = 0.0;}}   // a request from before the start is void
  last_mode_req_ = 0.0;
  if (after_error_) {RCLCPP_WARN(log_, "link is back: the robot stays in HOLD until it gets an ENABLE request"); after_error_ = false;}
  return CallbackReturn::SUCCESS;
}

// After a lost link, a restarted board or a failed start. SUCCESS makes the component "unconfigured", so it can be configured again without
// restarting the program. on_configure() then sends HOLD frames until the clocks agree, so a board that kept running is disabled first.
CallbackReturn GreenhouseRobotSystem::on_error(const rclcpp_lifecycle::State &)
{
  active_ = false; after_error_ = true; report_lost();
  for (Link & l : link_) {if (l.transport) {l.transport->close(); l.transport.reset();} l.have_state = l.have_ack = false;}
  return CallbackReturn::SUCCESS;
}

CallbackReturn GreenhouseRobotSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  for (int k = 0; k < 3; ++k) {for (Link & l : link_) {send_hold(l);}}
  return CallbackReturn::SUCCESS;
}

return_type GreenhouseRobotSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  cycle_us_ = host_now_us();
  bool link_ok = true, rebooted = false; std::string bad;
  for (Link & l : link_) {
    poll_link(l); const bool ok = fresh(l, host_now_us()); link_ok &= ok; rebooted |= l.rebooted;
    if (!ok) {bad += std::string(" no STATE from the ") + l.name + " ESP32;";}
    if (l.rebooted) {bad += std::string(" the ") + l.name + " ESP32 restarted;";}
  }
  update_imu(host_now_us());   // before the early return below: a lost base board must not leave old values behind
  if ((!link_ok || rebooted) && active_) {   // the robot never runs on one board: hold both (three frames, one may be lost), then report the error
    for (int k = 0; k < 3; ++k) {for (Link & l : link_) {send_hold(l);}}
    throttled("link", "stopping both ESP32s:" + bad); report_lost(); return return_type::ERROR;
  }
  merge_states();
  const gh_hw::StateMsg & s = st_;
  const double dt_state = 1.0 / gh_hw::kRateHz;
  const double s_nut = s.axis[gh_hw::STEER_NUT].pos - nut_zero_;
  const double wheel_cpu = gh_hw::kAxes[gh_hw::DRIVE].counts_per_unit;
  for (auto & J : joints_) {
    switch (J.role) {
      case Role::STEPPER: case Role::SERVO: J.pos = s.axis[J.axis].pos; J.vel = s.axis[J.axis].vel; break;
      case Role::KINGPIN_L: case Role::KINGPIN_R: {
        const int side = J.role == Role::KINGPIN_L ? 0 : 1;
        // measured by the steering-angle encoders when they are OK (protocol 3, student 2026-12-18); otherwise the CAD table of the executed nut
        const double d = (s.status & gh_hw::ST_KINGPIN_OK) ? gh_hw::kingpin_angle(side == 0 ? 1 : 0, s.kingpin_counts[side == 0 ? 1 : 0])
                                                          : (side == 0 ? gh_hw::left_from_nut(s_nut) : gh_hw::right_from_nut(s_nut));
        J.vel = (d - last_kp_[side]) / dt_state; last_kp_[side] = d; J.pos = d; break;
      }
      case Role::REAR_R: case Role::REAR_L: {
        const int k = J.role == Role::REAR_R ? 0 : 1;
        J.pos = wheel_cpu > 0 ? s.wheel_counts[k] / wheel_cpu : s.axis[gh_hw::DRIVE].pos; J.vel = s.wheel_vel[k]; break;
      }
      default: break;
    }
  }
  const double v_front = 0.5 * (s.wheel_vel[0] + s.wheel_vel[1]);   // estimate: front wheels are not measured
  front_wheel_pos_ += v_front * dt_state;
  for (auto & J : joints_) {
    if (J.role == Role::FRONT_WHEEL) {J.pos = front_wheel_pos_; J.vel = v_front;}
    if (J.role == Role::MIMIC) {J.pos = J.mult * joints_[J.master].pos; J.vel = J.mult * joints_[J.master].vel;}
  }
  if (s.status & gh_hw::ST_FAULT) {throttled("fault", "ESP32 fault code " + std::to_string(s.fault_code) + " (holding; see PROTOCOL.md)");}
  if (s.status & gh_hw::ST_ESTOP) {throttled("estop", "E-stop pressed", false);}
  auto flag = [](const gh_hw::StateMsg & m, uint16_t bit) {return (m.status & bit) != 0 ? 1.0 : 0.0;};
  auto status = [&](const std::string & g, const gh_hw::StateMsg & m, bool ok, double off_us, double delay_us) {
    set_gpio(g, "link_ok", ok); set_gpio(g, "enabled", flag(m, gh_hw::ST_ENABLED)); set_gpio(g, "estop", flag(m, gh_hw::ST_ESTOP));
    set_gpio(g, "watchdog", flag(m, gh_hw::ST_WATCHDOG)); set_gpio(g, "fault", flag(m, gh_hw::ST_FAULT)); set_gpio(g, "fault_code", m.fault_code);
    set_gpio(g, "clock_offset_us", off_us); set_gpio(g, "link_delay_us", delay_us); set_gpio(g, "clamp_count", m.clamp_count); set_gpio(g, "clamp_axes", m.clamp_axes);
  };
  const Link * worst = &link_[0]; for (const Link & l : link_) {if (l.sync.delay_us() > worst->sync.delay_us()) {worst = &l;}}
  status("esp32", s, link_ok, worst->sync.offset_us(), worst->sync.delay_us());             // the robot as a whole: what the supervisor reads
  for (const Link & l : link_) {status(std::string("esp32_") + l.name, l.st, fresh(l, host_now_us()), l.sync.offset_us(), l.sync.delay_us());}
  set_gpio("esp32", "position_valid_arm", flag(s, gh_hw::ST_POS_VALID_ARM)); set_gpio("esp32", "position_valid_steer", flag(s, gh_hw::ST_POS_VALID_STEER));
  set_gpio("esp32", "kingpin_ok", flag(s, gh_hw::ST_KINGPIN_OK));   // steering-angle encoders answering (protocol 3)
  set_gpio("esp32", "homing", flag(s, gh_hw::ST_HOMING)); set_gpio("esp32", "queue_depth", s.queue_depth); set_gpio("esp32", "battery_v", s.battery_v);
  return return_type::OK;
}

void GreenhouseRobotSystem::set_gpio(const std::string & gpio, const char * name, double v)
{
  auto it = gpio_state_.find(gpio + "/" + name); if (it != gpio_state_.end()) {it->second = v;}
}

// sample_clock_controller writes the ROS (system) time of the cycle; the stamps run on the steady clock, so only its AGE is used.
uint64_t GreenhouseRobotSystem::sample_time_us()
{
  const uint64_t fallback = cycle_us_ ? cycle_us_ : host_now_us();
  const auto it = gpio_cmd_.find("esp32/sample_time");
  if (it == gpio_cmd_.end() || !std::isfinite(it->second) || it->second <= 0.0) {return fallback;}
  // read both clocks at the same instant: if Linux interrupts in between (seen about once a minute, step 5), read again
  uint64_t now = 0; double age = 0.0;
  for (int k = 0; k < 5; ++k) {
    const auto a = std::chrono::steady_clock::now(); const auto s = std::chrono::system_clock::now(); const auto b = std::chrono::steady_clock::now();
    now = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(a.time_since_epoch()).count());
    age = std::chrono::duration<double>(s.time_since_epoch()).count() - it->second;
    if (b - a < std::chrono::microseconds(1)) {break;}
  }
  return age >= 0.0 && age < 0.8 / gh_hw::kRateHz ? now - static_cast<uint64_t>(std::llround(age * 1e6)) : fallback;   // older: the controller has stopped
}

// The base follows on from where it IS (and at the speed it has), not from where an interrupted command wanted it.
void GreenhouseRobotSystem::restart_base()
{
  const double v = 0.5 * (st_.wheel_vel[0] + st_.wheel_vel[1]);
  drive_.restart(st_.axis[gh_hw::DRIVE].pos + v * lead_time_, v);      // the first setpoint is executed lead_time_ from now
  nut_.restart(st_.axis[gh_hw::STEER_NUT].pos);
}

void GreenhouseRobotSystem::guard_arm()
{
  // the watchdog is not a reason: it ends by itself after a short silence of the Pi, and the path tolerance of the controller covers it
  const uint16_t s = st_.status; const bool on = (s & gh_hw::ST_ENABLED) && !(s & (gh_hw::ST_ESTOP | gh_hw::ST_FAULT));
  const bool arm_on = on && (s & gh_hw::ST_POS_VALID_ARM) && !(s & gh_hw::ST_HOMING);
  bool near = true, shear_ok = true;
  for (const auto & J : joints_) {
    if (J.role != Role::STEPPER && J.role != Role::SERVO) {continue;}
    const double e = J.cmd_pos - J.pos;                                    // NaN (no command yet): not near
    if (J.axis == gh_hw::SHEAR) {shear_ok = e > -kNearJoint;}              // opening is the safe direction: always allowed
    else {near = near && std::fabs(e) <= (J.axis == gh_hw::LIFT ? kNearLift : kNearJoint);}
  }
  arm_free_ = arm_on && (arm_free_ || near); shear_free_ = on && (shear_free_ || shear_ok);
  if (arm_on && !arm_free_) {throttled("stale_arm", "the arm waits: its controller still has the target from before the stop (send a new plan)", false);}
}

return_type GreenhouseRobotSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!active_) {return return_type::OK;}
  // Setpoints are stamped with the time the controllers sampled them for (sample_clock_controller; without it: the start of
  // read()), not the send time, not the nominal period: the stream the ESP32 interpolates then has positions and times that agree, whatever the Linux jitter.
  const uint64_t tc = sample_time_us();
  double dt = last_cycle_us_ && tc > last_cycle_us_ ? (tc - last_cycle_us_) * 1e-6 : period.seconds();
  if (!(dt > 1e-4 && dt < 0.2)) {dt = 1.0 / gh_hw::kRateHz;}
  // the ESP32 of the base was stopped, or this Pi was silent for too long: the base has braked, so its old target is stale
  const Link & base = link_[gh_hw::kAxisBoard[gh_hw::DRIVE]];
  if (!base.has(gh_hw::ST_ENABLED) || base.has(gh_hw::ST_ESTOP) || base.has(gh_hw::ST_FAULT) || base.has(gh_hw::ST_WATCHDOG) ||
    (last_cycle_us_ && tc > last_cycle_us_ + static_cast<uint64_t>(kRestartGap * 1e6))) {restart_base();}
  last_cycle_us_ = tc;
  gh_hw::CommandMsg c;
  // global mode: ENABLE for the first frames after activation (never automatically after an E-stop or fault), then
  // the one-shot request from the gpio command interface mode_request (1 enable, 2 hold, 3 home arm, 4 home steering,
  // 5 clear fault); the writer resets it to 0.
  if (enable_frames_ > 0) {c.mode = ModeRequest::ENABLE; --enable_frames_;}
  for (auto & [k, v] : gpio_cmd_) {
    if (k.size() >= 12 && k.compare(k.size() - 12, 12, "mode_request") == 0) {
      if (std::isfinite(v) && v != last_mode_req_ && v >= 1 && v <= 5) {c.mode = static_cast<ModeRequest>(static_cast<int>(v));}
      last_mode_req_ = std::isfinite(v) ? v : 0.0;
    }
  }
  for (auto & a : c.axis) {a.cmd = AxisCmd::TRACK;}
  guard_arm();
  for (auto & J : joints_) {
    if (J.role == Role::STEPPER || J.role == Role::SERVO) {
      const double ref = std::isfinite(J.cmd_pos) ? J.cmd_pos : J.last_ref;
      const bool free = J.axis == gh_hw::SHEAR ? shear_free_ : arm_free_;
      if (!free) {c.axis[J.axis].cmd = AxisCmd::HOLD; J.last_ref = ref; continue;}
      const double rd = std::isfinite(J.cmd_vel) ? J.cmd_vel : (ref - J.last_ref) / dt;
      c.axis[J.axis].ref = static_cast<float>(ref); c.axis[J.axis].ref_dot = static_cast<float>(rd); J.last_ref = ref;
    }
  }
  // steering: two kingpin references -> single-track angle -> nut (CAD table, clamped to the soft limits)
  const int kl = find(Role::KINGPIN_L), kr = find(Role::KINGPIN_R);
  if (kl >= 0 && kr >= 0) {
    double dl = joints_[kl].cmd_pos, dr = joints_[kr].cmd_pos;
    if (!std::isfinite(dl)) {dl = joints_[kl].pos;}
    if (!std::isfinite(dr)) {dr = joints_[kr].pos;}
    const auto & na = gh_hw::kAxes[gh_hw::STEER_NUT];
    const double s = std::clamp(gh_hw::nut_from_single_track(gh_hw::single_track(dl, dr)), na.lower, na.upper) + nut_zero_;
    const double vn = na.v_max / gh_hw::kLimitMargin;
    nut_.step(s, vn, vn / kNutRamp, dt);
    c.axis[gh_hw::STEER_NUT].ref = static_cast<float>(nut_.p); c.axis[gh_hw::STEER_NUT].ref_dot = static_cast<float>(nut_.v);
  }
  // drive: two rear-wheel velocity references -> carrier velocity (open differential: the mean) -> ramped -> position stream
  const int rr = find(Role::REAR_R), rl = find(Role::REAR_L);
  double v = 0.0; int nv = 0;
  for (int k : {rr, rl}) {if (k >= 0 && std::isfinite(joints_[k].cmd_vel)) {v += joints_[k].cmd_vel; ++nv;}}
  drive_.step(nv ? v / nv : 0.0, gh_hw::kAxes[gh_hw::DRIVE].a_max / gh_hw::kLimitMargin, dt, kDriveSoftStart);
  c.axis[gh_hw::DRIVE].ref = static_cast<float>(drive_.p); c.axis[gh_hw::DRIVE].ref_dot = static_cast<float>(drive_.v);
  // stop rule: while one board is stopped, both get HOLD; only the other requests pass (clear fault; the firmware refuses homing during a stop)
  const uint64_t now = host_now_us();
  if (c.mode == ModeRequest::ENABLE) {enable_us_ = now;}
  if (stop_both(now) && (c.mode == ModeRequest::NONE || c.mode == ModeRequest::ENABLE)) {
    if (c.mode == ModeRequest::ENABLE) {throttled("refused", "ENABLE refused: an ESP32 reports an E-stop or a fault", false);}
    c.mode = ModeRequest::HOLD; enable_frames_ = 0;
  }
  // the same cycle time on both boards' clocks, so the arm and the base execute the cycle together
  bool ok = true;
  for (Link & l : link_) {
    l.stamp_off += std::clamp(l.sync.offset_us() - l.stamp_off, -kSlewUs, kSlewUs);
    c.host_time_us = host_now_us(); c.t_exec_us = static_cast<uint64_t>(static_cast<double>(tc) + l.stamp_off + lead_time_ * 1e6);
    uint8_t f[gh_hw::kMaxFrame]; const size_t n = gh_hw::encode_frame(c, l.seq++, f);
    if (!n || !l.transport->write(f, n)) {throttled("write", std::string("serial write to the ") + l.name + " ESP32 failed"); ok = false;}
  }
  if (!ok) {for (Link & l : link_) {send_hold(l);} report_lost(); return return_type::ERROR;}   // a pulled USB cable is noticed here first
  return return_type::OK;
}

// After an error Humble drops the hardware but leaves the controllers running on the last values, so the status topic would go on saying "link ok,
// enabled" for a board that is gone. These two flags make the safety supervisor report it (joint states and the rest stay frozen).
void GreenhouseRobotSystem::report_lost()
{
  set_gpio("esp32", "link_ok", 0.0); set_gpio("esp32", "enabled", 0.0);
  for (const Link & l : link_) {
    const std::string g = std::string("esp32_") + l.name;
    set_gpio(g, "link_ok", 0.0); set_gpio(g, "enabled", 0.0);     // all ports are closed now, on_error()
  }
}

}  // namespace greenhouse_robot_hardware

PLUGINLIB_EXPORT_CLASS(greenhouse_robot_hardware::GreenhouseRobotSystem, hardware_interface::SystemInterface)
