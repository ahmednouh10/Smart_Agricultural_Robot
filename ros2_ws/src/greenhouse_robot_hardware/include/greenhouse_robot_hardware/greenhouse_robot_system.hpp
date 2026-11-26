// ros2_control SystemInterface for the real robot (Humble 2.x API): one serial link to the ESP32 (PROTOCOL.md).
// Joint names are the URDF's; the mapping to the ESP32 axes is fixed (hw_config.hpp):
//   lift/shoulder/elbow            STEP_STREAM  position (+ velocity) commands -> timestamped (q, qdot)
//   wrist_pitch, right_blade       SERVO_PWM    position (+ velocity) commands
//   left_blade                     mimic of right_blade (state only)
//   front_left/right_steering      2 kingpin position commands -> single-track angle -> ONE nut position (CAD linkage
//                                  table); kingpin states = table(executed nut position)
//   rear_right/left_wheel          2 velocity commands -> ONE drive carrier (mean), integrated to a position stream
//   front wheels                   state only (estimated from the rear wheels)
// Hardware parameters (<hardware><param>): transport serial|fake, port, baud, lead_time [s], link_timeout [s],
// steer_nut_zero_offset [m], fake_start_homed true|false.
#pragma once
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "greenhouse_robot_hardware/kinematics.hpp"
#include "greenhouse_robot_hardware/protocol.hpp"
#include "greenhouse_robot_hardware/transport.hpp"

namespace greenhouse_robot_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class GreenhouseRobotSystem : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // for tests
  Transport * transport() {return transport_.get();}

private:
  enum class Role { STEPPER, SERVO, MIMIC, KINGPIN_L, KINGPIN_R, REAR_R, REAR_L, FRONT_WHEEL };
  static constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
  struct Joint
  {
    std::string name; Role role = Role::STEPPER; int axis = -1;
    double pos = 0.0, vel = 0.0, eff = 0.0, cmd_pos = NaN, cmd_vel = NaN;
    double last_ref = 0.0;                // last position reference sent (NaN commands keep it)
    std::string mimic; double mult = 1.0; int master = -1;
  };

  void poll_link();
  bool send_mode(gh_hw::ModeRequest m, bool hold_all);
  void throttled(const char * key, const std::string & msg, bool error = true);
  int find(Role r) const;

  std::vector<Joint> joints_;
  std::map<std::string, double> gpio_state_, gpio_cmd_;
  std::unique_ptr<Transport> transport_;
  gh_hw::FrameSplitter split_;
  gh_hw::ClockSync sync_;
  gh_hw::StateMsg st_{}; bool have_state_ = false; uint64_t st_host_us_ = 0;
  gh_hw::HelloAckMsg ack_{}; bool have_ack_ = false;
  uint16_t seq_ = 0; int enable_frames_ = 0; double last_mode_req_ = 0.0;
  double nut_ref_ = 0.0, carrier_ = 0.0, front_wheel_pos_ = 0.0, last_kp_[2] = {0.0, 0.0};
  bool active_ = false;
  uint64_t cycle_us_ = 0, last_cycle_us_ = 0;
  // clock offset used to stamp setpoints: follows ClockSync but slews at <= kSlewUs per cycle, so a better round-trip
  // sample never makes the stamps (and the arm) jump
  double stamp_off_ = 0.0;
  static constexpr double kSlewUs = 5.0;   // host time at the start of this / the previous control cycle (read())

  // parameters
  std::string transport_kind_ = "serial", port_ = "/dev/ttyUSB0";
  uint32_t baud_ = gh_hw::kBaud; double lead_time_ = gh_hw::kLeadTime, link_timeout_ = gh_hw::kWatchdog;
  double nut_zero_ = 0.0; bool fake_homed_ = true;
  std::map<std::string, uint64_t> last_log_us_;
  rclcpp::Logger log_ = rclcpp::get_logger("GreenhouseRobotSystem");
};

}  // namespace greenhouse_robot_hardware
