// Plant parameters of the simulated ESP32: read from motors.yaml (the single source of numbers) at run time, with
// `--set dotted.path=value` overrides for the sensitivity cases (RULES.md section 6). Overrides are recorded.
#pragma once
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "greenhouse_esp32_sim/imu_model.hpp"
#include "greenhouse_esp32_sim/servo_model.hpp"
#include "greenhouse_esp32_sim/stepper_model.hpp"
#include "greenhouse_esp32_sim/dc_drive_model.hpp"
#include "greenhouse_robot_hardware/hw_config.hpp"

namespace gh_sim
{

class Params
{
public:
  static Params from_file(const std::string & path) {Params p; p.root_ = YAML::LoadFile(path); return p;}
  static Params from_string(const std::string & text) {Params p; p.root_ = YAML::Load(text); return p;}
  void set(const std::string & path, double v) {overrides_[path] = v;}
  // "a.b.c=1.5"
  void set_assignment(const std::string & s)
  {
    const auto eq = s.find('='); if (eq == std::string::npos) {throw std::runtime_error("--set expects path=value: " + s);}
    set(s.substr(0, eq), std::stod(s.substr(eq + 1)));
  }
  double get(const std::string & path) const
  {
    auto it = overrides_.find(path); if (it != overrides_.end()) {return it->second;}
    YAML::Node n = YAML::Clone(root_); size_t i = 0;
    while (i <= path.size()) {
      const size_t j = path.find('.', i); const std::string key = path.substr(i, j == std::string::npos ? j : j - i);
      n = n[key]; if (!n) {throw std::runtime_error("motors.yaml has no key " + path);}
      if (j == std::string::npos) {break;} i = j + 1;
    }
    return n.as<double>();
  }
  bool has(const std::string & path) const
  {
    try {get(path); return true;} catch (const std::exception &) {return false;}
  }
  const std::map<std::string, double> & overrides() const {return overrides_;}

  // ---- derived model parameters -------------------------------------------------------------------------------------
  // axis: gh_hw::LIFT, SHOULDER, ELBOW, STEER_NUT
  StepperParams stepper(int axis) const
  {
    using namespace gh_hw;
    const AxisConfig & c = kAxes[axis]; const std::string name = c.name; StepperParams p;
    const std::string mot = axis == STEER_NUT ? "steering" : name;                          // motors.yaml entry of the motor
    p.T_h = get(mot + ".torque"); p.full_steps = kFullSteps; p.N_r = kFullSteps / 4.0; p.mu = c.microsteps;
    p.eta = get(mot + ".efficiency");
    if (axis == LIFT) {p.K = 2.0 * M_PI / get(mot + ".lead");}
    else if (axis == STEER_NUT) {p.K = 2.0 * M_PI * get(mot + ".belt_ratio") / get(mot + ".screw_lead");}
    else {p.K = get(mot + ".ratio");}
    const std::string pa = "sim_plant.axes." + name;
    p.J_r = get(pa + ".rotor_inertia"); p.k_c = get(pa + ".coupling_stiffness"); p.backlash = get(pa + ".backlash");
    const std::string sp = "sim_plant.stepper.";
    p.w0 = get(sp + "pullout_zero_speed"); p.zeta = get(sp + "damping_ratio"); p.T_det = get(sp + "detent_torque");
    p.I_standby = get(sp + "standstill_current_factor"); p.standby_after = get(sp + "standstill_after");
    p.zeta_c = get(sp + "coupling_damping_ratio"); p.w_eps = get(sp + "friction_speed_eps"); p.dt_sub_max = get(sp + "substep_max");
    p.cpr = c.counts_per_unit > 0.0 ? c.counts_per_unit * 2.0 * M_PI / p.K : 0.0;          // counts per motor revolution (motor-shaft encoder)
    p.dir = c.dir; p.hold_on_estop = c.hold_on_estop;
    return p;
  }
  ServoParams servo(int axis) const
  {
    using namespace gh_hw;
    const AxisConfig & c = kAxes[axis]; const std::string name = c.name; ServoParams p; const std::string sp = "sim_plant.servo.";
    p.T_s = get(name + ".torque") * get(name + ".efficiency") / (name == "right_blade_joint" ? get(name + ".shared_by") : 1.0);
    p.w_nl = get(name + ".max_speed");
    p.deadband_us = get(sp + "deadband_us"); p.e_sat = get(sp + "proportional_band"); p.gear_friction = get(sp + "gear_friction");
    p.scale_error = get(sp + "scale_error"); p.offset_us = get(sp + "offset_us");
    p.center_us = c.pwm_center_us; p.us_per_rad = c.pwm_us_per_rad; p.dir = c.dir;
    p.output_inertia = get(sp + "axes." + name + ".output_inertia");
    return p;
  }
  DcDriveParams drive() const
  {
    DcDriveParams p; const std::string d = "drive_options.sg775.";
    p.T_s = get(d + "motor_stall_torque"); p.w0 = get(d + "motor_no_load_rpm") * 2.0 * M_PI / 60.0; p.V_nom = 12.0;
    p.gear = get(d + "gearbox_ratio") * get(d + "ratio"); p.eta = get(d + "gearbox_efficiency") * get(d + "efficiency");
    p.V_bat = get("sim_plant.drive.battery_voltage"); p.L = get("sim_plant.drive.inductance");
    p.R = p.V_nom / get(d + "stall_current"); p.rotor_inertia = get("sim_plant.drive.rotor_inertia");
    return p;
  }
  ImuParams imu() const
  {
    ImuParams p; const std::string s = "sim_plant.imu."; constexpr double deg = M_PI / 180.0, g = 9.81;      // datasheet units -> SI
    p.gyro = {get(s + "gyro_range") * deg, deg / get(s + "gyro_counts_per_dps"), get(s + "gyro_noise") * deg, get(s + "gyro_bias") * deg, get(s + "gyro_bias_walk") * deg, get(s + "scale_error")};
    p.accel = {get(s + "accel_range") * g, g / get(s + "accel_counts_per_g"), get(s + "accel_noise") * g, get(s + "accel_bias") * g, 0.0, get(s + "scale_error")};
    p.mount_error = get(s + "mount_error") * deg; p.lowpass_hz = get(s + "lowpass"); p.seed = static_cast<uint64_t>(get(s + "seed"));
    return p;
  }
  double timestep() const {return get("sim_plant.timestep");}

private:
  YAML::Node root_; std::map<std::string, double> overrides_;
};

}  // namespace gh_sim
