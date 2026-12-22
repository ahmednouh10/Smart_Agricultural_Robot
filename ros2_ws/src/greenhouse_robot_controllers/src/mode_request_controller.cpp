// ModeRequestController: the mission's mode requests (std_msgs/Float64MultiArray on ~/commands, data[0] = PROTOCOL.md 5.7 code) -> the command
// interface esp32/mode_request, each one once. forward_command_controller is not enough: it keeps writing the last value, and the hardware
// plugin acts on a change, so the same request twice in a row would be ignored.
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "mode_request_queue.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace greenhouse_robot_controllers
{
using controller_interface::CallbackReturn;

class ModeRequestController : public controller_interface::ControllerInterface
{
public:
  CallbackReturn on_init() override {auto_declare<std::string>("command_interface", "esp32/mode_request"); return CallbackReturn::SUCCESS;}
  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::INDIVIDUAL, {get_node()->get_parameter("command_interface").as_string()}};
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>("~/commands", rclcpp::QoS(10).reliable(),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
          if (get_node()->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {return;}
          if (m->data.empty() || !queue_.push(m->data[0])) {RCLCPP_WARN(get_node()->get_logger(), "mode request ignored: not a code 1..5, or too many waiting");}
        });
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {queue_.clear(); command_interfaces_[0].set_value(0.0); return CallbackReturn::SUCCESS;}
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {queue_.clear(); command_interfaces_[0].set_value(0.0); return CallbackReturn::SUCCESS;}
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    command_interfaces_[0].set_value(queue_.next()); return controller_interface::return_type::OK;
  }

private:
  ModeRequestQueue queue_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
};
}  // namespace greenhouse_robot_controllers

PLUGINLIB_EXPORT_CLASS(greenhouse_robot_controllers::ModeRequestController, controller_interface::ControllerInterface)
