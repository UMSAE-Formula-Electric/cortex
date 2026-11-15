#ifndef CORTEX_MCU_INTERFACE_ODOMETRY_PARAMETERS_HPP
#define CORTEX_MCU_INTERFACE_ODOMETRY_PARAMETERS_HPP

#include "rclcpp/rclcpp.hpp"

namespace cortex_mcu_interface::odometry
{
/// Declares, reads and refreshes the parameters of the odometry node.
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  /// Re-reads every parameter from the node. Called again whenever one is changed at runtime.
  void update_parameters();

  double steering_angle_offset_rad{};

private:
  void declare_parameters();

  rclcpp::Node & node_;
};
}  // namespace cortex_mcu_interface::odometry

#endif  // CORTEX_MCU_INTERFACE_ODOMETRY_PARAMETERS_HPP
