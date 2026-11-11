#ifndef CORTEX_MAPPING__INITIAL_POSE_GUESS__PARAMETERS_HPP_
#define CORTEX_MAPPING__INITIAL_POSE_GUESS__PARAMETERS_HPP_

#include "rclcpp/rclcpp.hpp"

namespace cortex_mapping::initial_pose_guess
{
/// Declares, reads and refreshes the parameters of the initial_pose_guess node.
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  /// Re-reads every parameter from the node. Called again whenever one is changed at runtime.
  void update_parameters();

  double wheel_radius_m{};

private:
  void declare_parameters();

  rclcpp::Node & node_;
};
}  // namespace cortex_mapping::initial_pose_guess

#endif  // CORTEX_MAPPING__INITIAL_POSE_GUESS__PARAMETERS_HPP_
