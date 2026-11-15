#ifndef CORTEX_MCU_INTERFACE_STEER_CONTROL_PARAMETERS_HPP
#define CORTEX_MCU_INTERFACE_STEER_CONTROL_PARAMETERS_HPP

#include "rclcpp/rclcpp.hpp"

namespace cortex_mcu_interface::steer_control
{
/// Declares, reads and refreshes the parameters of the steer_control node.
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  /// Re-reads every parameter from the node. Called again whenever one is changed at runtime.
  void update_parameters();

  /// Read once at startup: changing it at runtime does not change the timer period.
  double command_rate_hz{};
  double command_timeout_seconds{};
  double max_steering_angle_rad{};

private:
  void declare_parameters();

  rclcpp::Node & node_;
};
}  // namespace cortex_mcu_interface::steer_control

#endif  // CORTEX_MCU_INTERFACE_STEER_CONTROL_PARAMETERS_HPP
