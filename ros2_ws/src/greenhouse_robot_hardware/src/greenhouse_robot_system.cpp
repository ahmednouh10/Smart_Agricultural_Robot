#include "greenhouse_robot_hardware/greenhouse_robot_system.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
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
static const char * kGpioStates[] = {"link_ok", "enabled", "estop", "watchdog", "fault", "fault_code", "position_valid_arm",
  "position_valid_steer", "homing", "queue_depth", "clamp_count", "clamp_axes", "clock_offset_us", "link_delay_us", "battery_v"};

static std::string param(const hi::HardwareInfo & info, const std::string & k, const std::string & dflt)
{
  auto it = info.hardware_parameters.find(k); return it == info.hardware_parameters.end() ? dflt : it->second;
}

CallbackReturn GreenhouseRobotSystem::on_init(const hi::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  try {
    transport_kind_ = param(info, "transport", "serial"); port_ = param(info, "port", "/dev/ttyUSB0");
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
  for (const auto & g : info_.gpios) {
    for (const auto & s : g.state_interfaces) {gpio_state_[g.name + "/" + s.name] = 0.0;}
    for (const auto & c : g.command_interfaces) {gpio_cmd_[g.name + "/" + c.name] = 0.0;}
  }
  RCLCPP_INFO(log_, "%zu joints, transport %s%s, protocol %u, config 0x%08X, lead %.0f ms", joints_.size(), transport_kind_.c_str(),
    transport_kind_ == "serial" ? (" " + port_ + " @" + std::to_string(baud_)).c_str() : "", gh_hw::kProtocolVersion, gh_hw::kConfigHash,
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

void GreenhouseRobotSystem::poll_link()
{
  uint8_t buf[4096], pkt[gh_hw::kMaxPacket];
  for (int it = 0; it < 64; ++it) {
    const size_t n = transport_->read(buf, sizeof(buf));
    if (n == 0) {break;}
    const uint64_t t4 = host_now_us();
    split_.feed(buf, n, [&](const uint8_t * f, size_t k) {
      gh_hw::Packet p;
      if (!gh_hw::decode_frame(f, k, pkt, p)) {throttled("frame", "dropped a corrupt frame from the ESP32", false); return;}
      gh_hw::StateMsg s; gh_hw::HelloAckMsg a;
      if (gh_hw::parse(p, s)) {
        st_ = s; have_state_ = true; st_host_us_ = t4;
        sync_.add(s.echo_host_us, s.echo_rx_esp_us, s.esp_time_us, t4);
      } else if (gh_hw::parse(p, a)) {ack_ = a; have_ack_ = true;}
    });
  }
}

CallbackReturn GreenhouseRobotSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (transport_kind_ == "fake") {transport_ = std::make_unique<FakeTransport>(1234567, fake_homed_);}
  else {transport_ = std::make_unique<SerialTransport>(port_, baud_);}
  std::string err;
  if (!transport_->open(err)) {RCLCPP_FATAL(log_, "%s", err.c_str()); return CallbackReturn::ERROR;}
  have_ack_ = have_state_ = false; sync_.reset();
  // HELLO until HELLO_ACK (2 s), then wait for the first STATE frames (clock offset)
  const uint64_t t0 = host_now_us(); uint64_t last_hello = 0;
  // >= 30 round trips (~0.3 s) so the minimum-delay offset is good before the stamps start
  while (host_now_us() - t0 < 2000000 && !(have_ack_ && have_state_ && sync_.samples() >= 30)) {
    if (!have_ack_ && host_now_us() - last_hello > 200000) {
      gh_hw::HelloMsg h; h.host_time_us = host_now_us(); uint8_t f[gh_hw::kMaxFrame];
      transport_->write(f, gh_hw::encode_frame(h, seq_++, f)); last_hello = host_now_us();
    }
    if (have_ack_) {send_mode(ModeRequest::NONE, true);}   // HOLD frames: their echoes give the clock offset
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    poll_link();
  }
  if (!have_ack_) {RCLCPP_FATAL(log_, "no HELLO_ACK from the ESP32 within 2 s"); return CallbackReturn::ERROR;}
  if (ack_.protocol_version != gh_hw::kProtocolVersion || ack_.config_hash != gh_hw::kConfigHash) {
    RCLCPP_FATAL(log_, "ESP32 protocol %u / config 0x%08X, host protocol %u / config 0x%08X: regenerate hw_config.hpp and "
      "reflash the firmware from the same motors.yaml", ack_.protocol_version, ack_.config_hash, gh_hw::kProtocolVersion, gh_hw::kConfigHash);
    return CallbackReturn::ERROR;
  }
  if (!have_state_) {RCLCPP_FATAL(log_, "no STATE frames from the ESP32"); return CallbackReturn::ERROR;}
  RCLCPP_INFO(log_, "ESP32 firmware 0x%08X, clock offset %.0f us, round trip %.0f us", ack_.firmware_version,
    sync_.offset_us(), sync_.delay_us());
  return CallbackReturn::SUCCESS;
}

CallbackReturn GreenhouseRobotSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (transport_) {transport_->close(); transport_.reset();}
  return CallbackReturn::SUCCESS;
}

CallbackReturn GreenhouseRobotSystem::on_activate(const rclcpp_lifecycle::State &)
{
  poll_link();
  if (!have_state_ || host_now_us() - st_host_us_ > link_timeout_ * 1e6) {RCLCPP_FATAL(log_, "no recent STATE from the ESP32"); return CallbackReturn::ERROR;}
  read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 0));
  for (auto & J : joints_) {                          // hold where we are: commands = states (no jump on activation)
    J.cmd_pos = J.pos; J.cmd_vel = 0.0; J.last_ref = J.pos;
  }
  nut_ref_ = st_.axis[gh_hw::STEER_NUT].pos; carrier_ = st_.axis[gh_hw::DRIVE].pos;
  if (!(st_.status & gh_hw::ST_POS_VALID_ARM)) {RCLCPP_WARN(log_, "arm position not valid: request homing (gpio mode_request = 3)");}
  if (!(st_.status & gh_hw::ST_POS_VALID_STEER)) {RCLCPP_WARN(log_, "steering position not valid: request homing (gpio mode_request = 4)");}
  enable_frames_ = 5; active_ = true; last_cycle_us_ = 0; stamp_off_ = sync_.offset_us();
  return CallbackReturn::SUCCESS;
}

CallbackReturn GreenhouseRobotSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  for (int k = 0; k < 3; ++k) {send_mode(ModeRequest::HOLD, true);}
  return CallbackReturn::SUCCESS;
}

return_type GreenhouseRobotSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  cycle_us_ = host_now_us();   // the controllers sample their references for this instant (read -> update -> write)
  poll_link();
  const uint64_t now = host_now_us();
  const bool link_ok = have_state_ && now - st_host_us_ <= link_timeout_ * 1e6;
  if (!link_ok && active_) {throttled("link", "ESP32 link lost (no STATE frame for > link_timeout)"); return return_type::ERROR;}
  const gh_hw::StateMsg & s = st_;
  const double dt_state = 1.0 / gh_hw::kRateHz;
  const double s_nut = s.axis[gh_hw::STEER_NUT].pos - nut_zero_;
  const double wheel_cpu = gh_hw::kAxes[gh_hw::DRIVE].counts_per_unit;
  for (auto & J : joints_) {
    switch (J.role) {
      case Role::STEPPER: case Role::SERVO: J.pos = s.axis[J.axis].pos; J.vel = s.axis[J.axis].vel; break;
      case Role::KINGPIN_L: case Role::KINGPIN_R: {
        const int side = J.role == Role::KINGPIN_L ? 0 : 1;
        const double d = side == 0 ? gh_hw::left_from_nut(s_nut) : gh_hw::right_from_nut(s_nut);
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
  auto set = [&](const char * name, double v) {for (auto & [k, val] : gpio_state_) {if (k.size() > std::strlen(name) &&
    k.compare(k.size() - std::strlen(name), std::string::npos, name) == 0 && k[k.size() - std::strlen(name) - 1] == '/') {val = v;}}};
  set("link_ok", link_ok); set("enabled", (s.status & gh_hw::ST_ENABLED) != 0); set("estop", (s.status & gh_hw::ST_ESTOP) != 0);
  set("watchdog", (s.status & gh_hw::ST_WATCHDOG) != 0); set("fault", (s.status & gh_hw::ST_FAULT) != 0); set("fault_code", s.fault_code);
  set("position_valid_arm", (s.status & gh_hw::ST_POS_VALID_ARM) != 0); set("position_valid_steer", (s.status & gh_hw::ST_POS_VALID_STEER) != 0);
  set("homing", (s.status & gh_hw::ST_HOMING) != 0); set("queue_depth", s.queue_depth); set("clamp_count", s.clamp_count); set("clamp_axes", s.clamp_axes);
  set("clock_offset_us", sync_.offset_us()); set("link_delay_us", sync_.delay_us()); set("battery_v", s.battery_v);
  return return_type::OK;
}

bool GreenhouseRobotSystem::send_mode(ModeRequest m, bool hold_all)
{
  gh_hw::CommandMsg c; c.host_time_us = host_now_us(); c.mode = m;
  c.t_exec_us = static_cast<uint64_t>(static_cast<double>(c.host_time_us) + (active_ ? stamp_off_ : sync_.offset_us()) + lead_time_ * 1e6);
  for (auto & a : c.axis) {a.cmd = hold_all ? AxisCmd::HOLD : AxisCmd::TRACK;}
  uint8_t f[gh_hw::kMaxFrame]; const size_t n = gh_hw::encode_frame(c, seq_++, f);
  return n && transport_->write(f, n);
}

return_type GreenhouseRobotSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!active_) {return return_type::OK;}
  // Setpoints are stamped with the MEASURED start of their control cycle (not the send time, not the nominal
  // period): the stream the ESP32 interpolates then has positions and times that agree, whatever the Linux jitter.
  const uint64_t tc = cycle_us_ ? cycle_us_ : host_now_us();
  double dt = last_cycle_us_ && tc > last_cycle_us_ ? (tc - last_cycle_us_) * 1e-6 : period.seconds();
  if (!(dt > 1e-4 && dt < 0.2)) {dt = 1.0 / gh_hw::kRateHz;}
  last_cycle_us_ = tc;
  gh_hw::CommandMsg c; c.host_time_us = host_now_us();
  stamp_off_ += std::clamp(sync_.offset_us() - stamp_off_, -kSlewUs, kSlewUs);
  c.t_exec_us = static_cast<uint64_t>(static_cast<double>(tc) + stamp_off_ + lead_time_ * 1e6);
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
  for (auto & J : joints_) {
    if (J.role == Role::STEPPER || J.role == Role::SERVO) {
      const double ref = std::isfinite(J.cmd_pos) ? J.cmd_pos : J.last_ref;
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
    c.axis[gh_hw::STEER_NUT].ref = static_cast<float>(s); c.axis[gh_hw::STEER_NUT].ref_dot = static_cast<float>((s - nut_ref_) / dt);
    nut_ref_ = s;
  }
  // drive: two rear-wheel velocity references -> carrier velocity (open differential: the mean) -> position stream
  const int rr = find(Role::REAR_R), rl = find(Role::REAR_L);
  double v = 0.0; int nv = 0;
  for (int k : {rr, rl}) {if (k >= 0 && std::isfinite(joints_[k].cmd_vel)) {v += joints_[k].cmd_vel; ++nv;}}
  v = nv ? v / nv : 0.0; carrier_ += v * dt;
  c.axis[gh_hw::DRIVE].ref = static_cast<float>(carrier_); c.axis[gh_hw::DRIVE].ref_dot = static_cast<float>(v);
  uint8_t f[gh_hw::kMaxFrame]; const size_t n = gh_hw::encode_frame(c, seq_++, f);
  if (!n || !transport_->write(f, n)) {throttled("write", "serial write to the ESP32 failed"); return return_type::ERROR;}
  return return_type::OK;
}

}  // namespace greenhouse_robot_hardware

PLUGINLIB_EXPORT_CLASS(greenhouse_robot_hardware::GreenhouseRobotSystem, hardware_interface::SystemInterface)
