#ifndef CORTEX_PLANNING__LOCAL_PATH__PARAMETERS_HPP_
#define CORTEX_PLANNING__LOCAL_PATH__PARAMETERS_HPP_

#include "rclcpp/rclcpp.hpp"

namespace cortex_planning::local_path
{
/// Declares, reads and refreshes the parameters of the local_path node.
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  /// Re-reads every parameter from the node. Called again whenever one is changed at runtime.
  void update_parameters();

  double lookahead_distance_m{};
  double path_point_spacing_m{};

private:
  void declare_parameters();

  rclcpp::Node & node_;
};
}  // namespace cortex_planning::local_path

#endif  // CORTEX_PLANNING__LOCAL_PATH__PARAMETERS_HPP_
