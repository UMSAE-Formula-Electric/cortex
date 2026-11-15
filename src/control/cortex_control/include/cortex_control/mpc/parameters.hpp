#ifndef CORTEX_CONTROL_MPC_PARAMETERS_HPP
#define CORTEX_CONTROL_MPC_PARAMETERS_HPP

#include "rclcpp/rclcpp.hpp"

namespace cortex_control::mpc
{
/// Declares, reads and refreshes the parameters of the mpc node.
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  /// Re-reads every parameter from the node. Called again whenever one is changed at runtime.
  void update_parameters();

  /// Read once at startup: changing it at runtime does not change the timer period.
  double control_rate_hz{};
  int horizon_steps{};
  double target_speed_mps{};
  double max_steering_angle_rad{};

private:
  void declare_parameters();

  rclcpp::Node & node_;
};
}  // namespace cortex_control::mpc

#endif  // CORTEX_CONTROL_MPC_PARAMETERS_HPP
