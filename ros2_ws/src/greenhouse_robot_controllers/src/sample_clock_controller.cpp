// SampleClockController (roadmap step 5, docs/rnd/2026-12-16/STEP5_MOTION_DESIGN.md, part F)
// Hands the time for which the controllers computed this cycle's references to the hardware plugin, through the command interface
// <command_interface> (default esp32/sample_time, seconds). Every controller of one cycle gets the same time, but the hardware plugin does not:
// its read() and write() get their own. Stamping the setpoints with an estimate is not good enough: the ESP32 interpolates between setpoints
// 10 ms apart, and 5 us of scatter between stamp and sampling time already looks like more acceleration than its clamp allows.
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace greenhouse_robot_controllers
{
using controller_interface::CallbackReturn;

class SampleClockController : public controller_interface::ControllerInterface
{
public:
  CallbackReturn on_init() override {auto_declare<std::string>("command_interface", "esp32/sample_time"); return CallbackReturn::SUCCESS;}
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::INDIVIDUAL, {get_node()->get_parameter("command_interface").as_string()}};
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {command_interfaces_[0].set_value(0.0); return CallbackReturn::SUCCESS;}
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    command_interfaces_[0].set_value(time.seconds()); return controller_interface::return_type::OK;
  }
};
}  // namespace greenhouse_robot_controllers

PLUGINLIB_EXPORT_CLASS(greenhouse_robot_controllers::SampleClockController, controller_interface::ControllerInterface)
