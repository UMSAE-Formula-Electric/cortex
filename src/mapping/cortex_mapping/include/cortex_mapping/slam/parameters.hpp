#ifndef CORTEX_MAPPING__SLAM__PARAMETERS_HPP_
#define CORTEX_MAPPING__SLAM__PARAMETERS_HPP_

#include "rclcpp/rclcpp.hpp"

namespace cortex_mapping::slam
{
/// Declares, reads and refreshes the parameters of the slam node.
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  /// Re-reads every parameter from the node. Called again whenever one is changed at runtime.
  void update_parameters();

  double local_map_range_m{};
  double association_distance_m{};

private:
  void declare_parameters();

  rclcpp::Node & node_;
};
}  // namespace cortex_mapping::slam

#endif  // CORTEX_MAPPING__SLAM__PARAMETERS_HPP_
