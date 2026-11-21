// DifferentialEffortController
// ----------------------------
// Models the real drive train: ONE motor -> final drive -> OPEN differential -> two rear wheels.
//  * Rear wheels: one speed PID on the MEAN rear-wheel speed gives one axle torque; an open differential
//    splits it EQUALLY, so each rear wheel gets torque / 2.
//  * Steering, steering_mode "kingpin" (default, URDF/Gazebo model): one position PID per kingpin, output = effort.
//  * Steering, steering_mode "nut" (MuJoCo CAD linkage model, as the real robot): ONE stepper drives the lead-screw
//    nut of the closed-loop linkage. The two kingpin references of ackermann_steering_controller are reduced to one
//    single-track angle (tan d = 2 tan dL tan dR / (tan dL + tan dR), the Ackermann centre), mapped to a nut position
//    by the linkage table (nut.table_angle -> nut.table_position, generated from the CAD geometry), shaped as a
//    trapezoidal profile (stepper speed and acceleration ramp, as a stepper driver), then a position PID gives the nut force, limited by the stepper pull-out curve through the
//    belt and screw: F <= T_po * 2 pi belt / lead * efficiency. The kingpins are passive (moved by the linkage).
//  * The speed reference is ramped with max_wheel_accel [rad/s^2] (math model: a = 0.4 m/s^2 -> 0.4 / r).
//  * drive_input "torque" (paper Fig. 11 test): no speed PID; the motor gives a CONSTANT torque motor_torque [N m]
//    in the commanded direction while a speed is commanded (0 when none), still clamped by the motor curve below.
//  * Motor limits (BEFORE the torque split, so the sim cannot make torque the motor cannot):
//      drive DC motor:   |T_m| <= T_stall * (1 - w_m / w_0) while driving (w_m = ratio * mean wheel speed);
//                        axle torque = T_m * ratio * efficiency
//      steering stepper: |T_m| <= T_hold * (1 - |w_m| / w_max) (pull-out); kingpin torque = T_m * ratio * efficiency / 2
//
// It is a chainable controller: ackermann_steering_controller writes its wheel-speed and steering-angle
// commands into this controller's reference interfaces (instead of into the hardware):
//   <name>/rear_right_wheel_joint/velocity, <name>/rear_left_wheel_joint/velocity,
//   <name>/front_right_steering_joint/position, <name>/front_left_steering_joint/position
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace greenhouse_robot_controllers
{
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;

// Minimal PID with integral clamp.
struct Pid
{
  double p{0}, i{0}, d{0}, i_clamp{0}, integral{0};
  double step(double error, double error_rate, double dt)
  {
    integral = std::clamp(integral + error * dt, -i_clamp, i_clamp);
    return p * error + i * integral + d * error_rate;
  }
};

class DifferentialEffortController : public controller_interface::ChainableControllerInterface
{
public:
  CallbackReturn on_init() override
  {
    auto_declare<std::vector<std::string>>("rear_wheels", {});      // [right, left]
    auto_declare<std::vector<std::string>>("steering_joints", {});  // [right, left]
    for (const std::string g : {"speed_pid", "steering_pid"}) {
      for (const std::string k : {"p", "i", "d", "i_clamp"}) auto_declare<double>(g + "." + k, 0.0);
    }
    for (const std::string k : {"drive_motor.stall_torque", "drive_motor.no_load_speed", "drive_motor.ratio",
                                 "drive_motor.efficiency", "steer_motor.holding_torque", "steer_motor.max_speed",
                                 "steer_motor.ratio", "steer_motor.efficiency"}) auto_declare<double>(k, 0.0);
    auto_declare<double>("max_wheel_accel", 0.0);       // speed-reference ramp [rad/s^2], 0 = off
    auto_declare<std::string>("drive_input", "speed");  // speed (PID) | torque (constant motor_torque)
    auto_declare<std::string>("steering_mode", "kingpin");   // kingpin | nut
    auto_declare<std::string>("nut.joint", "");
    auto_declare<std::vector<double>>("nut.table_angle", {});     // single-track angle [rad], strictly increasing
    auto_declare<std::vector<double>>("nut.table_position", {});  // nut joint position [m]
    for (const std::string k : {"nut.screw_lead", "nut.belt_ratio", "nut.max_speed_fraction", "nut.max_accel"}) auto_declare<double>(k, 0.0);
    for (const std::string k : {"p", "i", "d", "i_clamp"}) auto_declare<double>("nut_pid." + k, 0.0);
    auto_declare<double>("motor_torque", 0.0);          // [N m] at the motor, used when drive_input = torque
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    auto n = get_node();
    wheels_ = n->get_parameter("rear_wheels").as_string_array();
    steer_ = n->get_parameter("steering_joints").as_string_array();
    if (wheels_.size() != 2 || steer_.size() != 2) {
      RCLCPP_ERROR(n->get_logger(), "need exactly 2 rear_wheels and 2 steering_joints");
      return CallbackReturn::ERROR;
    }
    auto read_pid = [&](const std::string & g, Pid & pid) {
      pid.p = n->get_parameter(g + ".p").as_double();
      pid.i = n->get_parameter(g + ".i").as_double();
      pid.d = n->get_parameter(g + ".d").as_double();
      pid.i_clamp = n->get_parameter(g + ".i_clamp").as_double();
    };
    read_pid("speed_pid", speed_pid_);
    read_pid("steering_pid", steer_pid_[0]);
    read_pid("steering_pid", steer_pid_[1]);
    auto d = [&](const std::string & k) { return n->get_parameter(k).as_double(); };
    drive_ = {d("drive_motor.stall_torque"), d("drive_motor.no_load_speed"), d("drive_motor.ratio"), d("drive_motor.efficiency")};
    steer_m_ = {d("steer_motor.holding_torque"), d("steer_motor.max_speed"), d("steer_motor.ratio"), d("steer_motor.efficiency")};
    // The torque-speed limits divide by speed and ratio: a missing (0) or invalid motor parameter would give NaN or
    // infinite effort commands. Refuse to configure instead.
    for (const auto & [label, m] : {std::pair<const char *, const Motor &>{"drive_motor", drive_}, {"steer_motor", steer_m_}}) {
      if (!(m.torque > 0.0 && m.speed > 0.0 && m.ratio > 0.0 && m.eff > 0.0 && m.eff <= 1.0)) {
        RCLCPP_ERROR(n->get_logger(), "%s: torque, speed and ratio must be > 0 and 0 < efficiency <= 1 "
          "(got torque %.3f, speed %.3f, ratio %.3f, efficiency %.3f)", label, m.torque, m.speed, m.ratio, m.eff);
        return CallbackReturn::ERROR;
      }
    }
    for (const Pid * pid : {&speed_pid_, &steer_pid_[0]}) {
      if (pid->p < 0.0 || pid->i < 0.0 || pid->d < 0.0 || pid->i_clamp < 0.0) {
        RCLCPP_ERROR(n->get_logger(), "PID gains and i_clamp must be >= 0");
        return CallbackReturn::ERROR;
      }
    }
    const std::string mode = n->get_parameter("steering_mode").as_string();
    nut_mode_ = mode == "nut";
    if (!nut_mode_ && mode != "kingpin") {
      RCLCPP_ERROR(n->get_logger(), "steering_mode must be kingpin or nut");
      return CallbackReturn::ERROR;
    }
    if (nut_mode_) {
      nut_joint_ = n->get_parameter("nut.joint").as_string();
      tab_a_ = n->get_parameter("nut.table_angle").as_double_array();
      tab_s_ = n->get_parameter("nut.table_position").as_double_array();
      const double lead = d("nut.screw_lead"), belt = d("nut.belt_ratio"), vfrac = d("nut.max_speed_fraction");
      amax_ = d("nut.max_accel");
      read_pid("nut_pid", nut_pid_);
      bool ok = !nut_joint_.empty() && tab_a_.size() >= 2 && tab_a_.size() == tab_s_.size() && lead > 0.0 && belt > 0.0 &&
                vfrac > 0.0 && vfrac <= 1.0 && amax_ > 0.0 && nut_pid_.p >= 0.0 && nut_pid_.i >= 0.0 && nut_pid_.d >= 0.0 && nut_pid_.i_clamp >= 0.0;
      for (size_t k = 1; ok && k < tab_a_.size(); ++k) ok = tab_a_[k] > tab_a_[k - 1];
      if (!ok) {
        RCLCPP_ERROR(n->get_logger(), "steering_mode nut: need nut.joint, nut.table_angle (strictly increasing) and "
          "nut.table_position of equal size >= 2, screw_lead > 0, belt_ratio > 0, 0 < max_speed_fraction <= 1, max_accel > 0, gains >= 0");
        return CallbackReturn::ERROR;
      }
      k_tr_ = 2.0 * M_PI * belt / lead;                    // motor rad per metre of nut travel
      v_lim_ = vfrac * steer_m_.speed / k_tr_;               // reference speed limit (stepper step rate)
      RCLCPP_INFO(n->get_logger(), "steering_mode nut: joint %s, table %zu points, angle %.3f..%.3f rad, nut %.4f..%.4f m, "
        "nut speed limit %.4f m/s, acceleration %.3f m/s2", nut_joint_.c_str(), tab_a_.size(), tab_a_.front(), tab_a_.back(),
        tab_s_.front(), tab_s_.back(), v_lim_, amax_);
    }
    max_accel_ = n->get_parameter("max_wheel_accel").as_double();
    if (max_accel_ < 0.0) {
      RCLCPP_ERROR(n->get_logger(), "max_wheel_accel must be >= 0 (0 = no ramp)");
      return CallbackReturn::ERROR;
    }
    torque_input_ = n->get_parameter("drive_input").as_string() == "torque";
    motor_torque_ = n->get_parameter("motor_torque").as_double();
    reference_interfaces_.assign(4, 0.0);  // [v_right, v_left, steer_right, steer_left]
    return CallbackReturn::SUCCESS;
  }

  // Commands: effort on the 2 rear wheels and the 2 kingpins.
  InterfaceConfiguration command_interface_configuration() const override
  {
    if (nut_mode_) return {interface_configuration_type::INDIVIDUAL, {wheels_[0] + "/effort", wheels_[1] + "/effort", nut_joint_ + "/effort"}};
    return {interface_configuration_type::INDIVIDUAL,
            {wheels_[0] + "/effort", wheels_[1] + "/effort", steer_[0] + "/effort", steer_[1] + "/effort"}};
  }

  // States: wheel velocities, kingpin positions and velocities.
  InterfaceConfiguration state_interface_configuration() const override
  {
    if (nut_mode_)
      return {interface_configuration_type::INDIVIDUAL,
              {wheels_[0] + "/velocity", wheels_[1] + "/velocity", nut_joint_ + "/position", nut_joint_ + "/velocity"}};
    return {interface_configuration_type::INDIVIDUAL,
            {wheels_[0] + "/velocity", wheels_[1] + "/velocity", steer_[0] + "/position", steer_[0] + "/velocity",
             steer_[1] + "/position", steer_[1] + "/velocity"}};
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), 0.0);
    speed_pid_.integral = steer_pid_[0].integral = steer_pid_[1].integral = nut_pid_.integral = 0.0;
    v_ramp_ = 0.0;
    if (nut_mode_) { s_ramp_ = state_interfaces_[2].get_value(); v_nut_ = 0.0; }   // start from where the nut is, at rest
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    for (auto & c : command_interfaces_) c.set_value(0.0);
    return CallbackReturn::SUCCESS;
  }

protected:
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override
  {
    const std::string name = get_node()->get_name();
    std::vector<hardware_interface::CommandInterface> refs;
    refs.emplace_back(name, wheels_[0] + "/" + hardware_interface::HW_IF_VELOCITY, &reference_interfaces_[0]);
    refs.emplace_back(name, wheels_[1] + "/" + hardware_interface::HW_IF_VELOCITY, &reference_interfaces_[1]);
    refs.emplace_back(name, steer_[0] + "/" + hardware_interface::HW_IF_POSITION, &reference_interfaces_[2]);
    refs.emplace_back(name, steer_[1] + "/" + hardware_interface::HW_IF_POSITION, &reference_interfaces_[3]);
    return refs;
  }

  // Only used in chained mode (references come from ackermann_steering_controller).
  return_type update_reference_from_subscribers() override { return return_type::OK; }

  return_type update_and_write_commands(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();

    // Drive: ONE speed loop on the mean rear-wheel speed (= differential carrier speed).
    double v_ref = 0.5 * (ref(0) + ref(1));
    if (max_accel_ > 0.0) {  // acceleration limit
      v_ramp_ += std::clamp(v_ref - v_ramp_, -max_accel_ * dt, max_accel_ * dt);
      v_ref = v_ramp_;
    }
    const double v_meas = 0.5 * (state_interfaces_[0].get_value() + state_interfaces_[1].get_value());
    const double w_m = drive_.ratio * v_meas;                      // motor shaft speed [rad/s]
    double t_m;                                                    // requested motor torque
    if (torque_input_) {                                           // open loop: constant torque, no speed regulation
      const double v_cmd = 0.5 * (ref(0) + ref(1));
      t_m = std::abs(v_cmd) > 1e-3 ? std::copysign(motor_torque_, v_cmd) : 0.0;
    } else {
      t_m = speed_pid_.step(v_ref - v_meas, 0.0, dt) / (drive_.ratio * drive_.eff);
    }
    // DC motor torque-speed limit (driving quadrant: linear; braking: up to stall)
    const double t_max = drive_.torque * std::clamp(1.0 - std::copysign(1.0, t_m) * w_m / drive_.speed, 0.0, 1.0);
    const double axle = std::clamp(t_m, -t_max, t_max) * drive_.ratio * drive_.eff;
    command_interfaces_[0].set_value(0.5 * axle);  // open differential: equal torque split
    command_interfaces_[1].set_value(0.5 * axle);

    if (nut_mode_) update_steering_nut(dt); else update_steering_kingpin(dt);
    return return_type::OK;
  }

private:
  // Single-track angle of a (left, right) steer pair = Ackermann centre: tan d = 2 tan dL tan dR / (tan dL + tan dR)
  // (same formula as steering_linkage.bicycle in greenhouse_robot_mujoco, which builds the nut table).
  static double single_track(double dl, double dr)
  {
    const double tl = std::tan(dl), tr = std::tan(dr);
    return (std::abs(tl + tr) > 1e-9 && tl * tr > 0.0) ? std::atan(2.0 * tl * tr / (tl + tr)) : 0.5 * (dl + dr);
  }

  // reference i, 0 when not finite (no command yet)
  double ref(size_t i) const { return std::isfinite(reference_interfaces_[i]) ? reference_interfaces_[i] : 0.0; }

  // steering_mode nut: Ackermann references -> single-track angle -> nut position (linkage table) -> trapezoidal
  // reference (stepper driver) -> position PID (D on the error rate) -> nut force, limited by the pull-out curve.
  void update_steering_nut(double dt)
  {
    const double delta = std::clamp(single_track(ref(3), ref(2)), tab_a_.front(), tab_a_.back());
    const size_t k = std::clamp<size_t>(std::upper_bound(tab_a_.begin(), tab_a_.end(), delta) - tab_a_.begin(), 1, tab_a_.size() - 1);
    const double f = (delta - tab_a_[k - 1]) / (tab_a_[k] - tab_a_[k - 1]);
    const double s_target = tab_s_[k - 1] + f * (tab_s_[k] - tab_s_[k - 1]);
    const double e = s_target - s_ramp_;
    const double v_des = std::copysign(std::min(v_lim_, std::sqrt(2.0 * amax_ * std::abs(e))), e);
    v_nut_ += std::clamp(v_des - v_nut_, -amax_ * dt, amax_ * dt);
    if (std::abs(e) <= std::abs(v_nut_) * dt) { s_ramp_ = s_target; v_nut_ = 0.0; }   // arrive without overshoot
    else s_ramp_ += v_nut_ * dt;
    const double s = state_interfaces_[2].get_value(), v = state_interfaces_[3].get_value();
    const double force = nut_pid_.step(s_ramp_ - s, v_nut_ - v, dt);
    const double t_po = steer_m_.torque * std::clamp(1.0 - std::abs(k_tr_ * v) / steer_m_.speed, 0.0, 1.0);
    const double f_max = t_po * k_tr_ * steer_m_.eff;
    command_interfaces_[2].set_value(std::clamp(force, -f_max, f_max));
  }

  // steering_mode kingpin: one position PID per kingpin (URDF/Gazebo model).
  void update_steering_kingpin(double dt)
  {
    // Steering: position PID -> effort, per kingpin (D term acts on the measured velocity), limited by the stepper
    // pull-out curve (one motor for both kingpins: each kingpin gets half the motor torque x ratio x efficiency).
    const double ws = steer_m_.ratio * 0.5 * (state_interfaces_[3].get_value() + state_interfaces_[5].get_value());
    const double t_po = steer_m_.torque * std::clamp(1.0 - std::abs(ws) / steer_m_.speed, 0.0, 1.0);
    const double tau_max = 0.5 * t_po * steer_m_.ratio * steer_m_.eff;
    for (size_t k = 0; k < 2; ++k) {
      const double pos = state_interfaces_[2 + 2 * k].get_value();
      const double vel = state_interfaces_[3 + 2 * k].get_value();
      const double tau = steer_pid_[k].step(ref(2 + k) - pos, -vel, dt);
      command_interfaces_[2 + k].set_value(std::clamp(tau, -tau_max, tau_max));
    }
  }

  std::vector<std::string> wheels_, steer_;
  Pid speed_pid_, steer_pid_[2];
  struct Motor { double torque{0}, speed{1}, ratio{1}, eff{1}; } drive_, steer_m_;
  double max_accel_{0.0}, v_ramp_{0.0}, motor_torque_{0.0};
  bool torque_input_{false};
  // steering_mode nut
  bool nut_mode_{false};
  std::string nut_joint_;
  std::vector<double> tab_a_, tab_s_;
  double amax_{0.0}, k_tr_{1.0}, v_lim_{0.0}, s_ramp_{0.0}, v_nut_{0.0};
  Pid nut_pid_;
};

}  // namespace greenhouse_robot_controllers

PLUGINLIB_EXPORT_CLASS(
  greenhouse_robot_controllers::DifferentialEffortController, controller_interface::ChainableControllerInterface)
