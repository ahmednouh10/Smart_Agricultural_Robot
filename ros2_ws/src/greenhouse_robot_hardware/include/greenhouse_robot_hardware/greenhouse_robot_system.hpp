// ros2_control SystemInterface for the real robot (Humble 2.x API): one serial link to each of the two ESP32s (PROTOCOL.md).
// Board "arm" and board "base" each run the axes hw_config.hpp gives them. If one stops (E-stop, fault, link, reboot) both stop.
// Joint names are the URDF's; the mapping to the ESP32 axes is fixed (hw_config.hpp):
//   lift/shoulder/elbow            STEP_STREAM  position (+ velocity) commands -> timestamped (q, qdot)
//   wrist_pitch, right_blade       SERVO_PWM    position (+ velocity) commands
//   left_blade                     mimic of right_blade (state only)
//   front_left/right_steering      2 kingpin position commands -> single-track angle -> ONE nut position (CAD linkage
//                                  table); kingpin states = table(executed nut position)
//   rear_right/left_wheel          2 velocity commands -> ONE drive carrier (mean), integrated to a position stream
//   front wheels                   state only (estimated from the rear wheels)
// Hardware parameters (<hardware><param>): transport serial|fake, port_<board> (one board since 2026-12-18: port_robot), baud, lead_time [s], link_timeout [s],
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

#include "greenhouse_robot_hardware/command_shaper.hpp"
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
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;   // closes the ports; the component can then be configured again (link_keeper does)
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // for tests
  Transport * transport(int board) {return link_[board].transport.get();}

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

  // one serial link = one ESP32, with its own clock
  struct Link
  {
    uint8_t board = 0; const char * name = ""; std::string port;
    std::unique_ptr<Transport> transport; gh_hw::FrameSplitter split; gh_hw::ClockSync sync;
    gh_hw::StateMsg st{}; bool have_state = false; uint64_t st_host_us = 0;
    gh_hw::HelloAckMsg ack{}; bool have_ack = false;
    uint16_t seq = 0; bool rebooted = false;
    // clock offset used to stamp setpoints: follows ClockSync but slews at <= kSlewUs per cycle, so a better round-trip
    // sample never makes the stamps (and the arm) jump
    double stamp_off = 0.0;
    bool has(uint16_t bit) const {return (st.status & bit) != 0;}
  };
  void poll_link(Link & l);
  bool fresh(const Link & l, uint64_t now) const {return l.have_state && now - l.st_host_us <= link_timeout_ * 1e6;}
  void merge_states();                                // st_ = every axis from the board that owns it
  void update_imu(uint64_t now);                      // base board's IMU sample -> state interfaces; NaN if it is not a recent one
  bool send_hold(Link & l);                           // HOLD request + all axes on hold
  bool stop_both(uint64_t now);                       // true: one board stopped, so the other must too
  void report_lost();                                 // link_ok = enabled = 0 in the status
  void set_gpio(const std::string & gpio, const char * name, double v);
  void throttled(const char * key, const std::string & msg, bool error = true);
  int find(Role r) const;

  std::vector<Joint> joints_;
  std::map<std::string, double> gpio_state_, gpio_cmd_, sensor_state_;
  std::array<Link, gh_hw::kNumBoards> link_;
  static constexpr int kSensorBoard = gh_hw::kAxisBoard[gh_hw::DRIVE];   // IMU, battery and wheel encoders sit on the board that runs the drive
  std::string ports_text() const {std::string t; for (const Link & l : link_) {t += std::string(t.empty() ? "" : ", ") + l.name + " " + l.port;} return t;}
  gh_hw::StateMsg st_{};                                // both boards merged
  int enable_frames_ = 0; double last_mode_req_ = 0.0;
  uint64_t enable_us_ = 0, differ_since_us_ = 0;         // last ENABLE sent; since when the boards disagree on enabled / watchdog
  static constexpr uint64_t kEnableGraceUs = 100000;    // a board needs a round trip to report that it is enabled
  static constexpr uint64_t kDifferUs = 30000;          // STATE frames of the two boards are up to 10 ms apart: shorter is not a disagreement
  VelocityRamp drive_; PositionRamp nut_;               // what is sent to the base: ramped, see command_shaper.hpp
  void restart_base();
  // After a stop or a homing the arm controller still holds its OLD target. The arm (and the shear) get HOLD until the command starts where the
  // joint is (a new plan does), so nothing drives to an old target by itself when ENABLE arrives. The arm joints are released together.
  void guard_arm();
  bool arm_free_ = false, shear_free_ = false;
  static constexpr double kNearLift = 0.002, kNearJoint = 0.03;   // m, rad: more than one 10 ms cycle at full speed (0.4 mm, 0.015 rad)
  uint64_t sample_time_us();                            // steady-clock time for which the controllers sampled this cycle's references
  double front_wheel_pos_ = 0.0, last_kp_[2] = {0.0, 0.0};
  bool active_ = false;
  bool after_error_ = false;                            // the next activation follows a lost link: it stays in HOLD, only a request enables
  uint64_t cycle_us_ = 0, last_cycle_us_ = 0;   // host time at the start of the last read(); stamp of the previous setpoints
  static constexpr double kSlewUs = 1.0;                // 100 ppm: follows crystal drift; more would itself ask for acceleration (step 5)

  // parameters
  std::string transport_kind_ = "serial";
  uint32_t baud_ = gh_hw::kBaud; double lead_time_ = gh_hw::kLeadTime, link_timeout_ = gh_hw::kWatchdog;
  double nut_zero_ = 0.0; bool fake_homed_ = true;
  std::map<std::string, uint64_t> last_log_us_;
  rclcpp::Logger log_ = rclcpp::get_logger("GreenhouseRobotSystem");
};

}  // namespace greenhouse_robot_hardware
