#ifndef CORTEX_PERCEPTION__SENSOR_FUSION__PARAMETERS_HPP_
#define CORTEX_PERCEPTION__SENSOR_FUSION__PARAMETERS_HPP_

#include "rclcpp/rclcpp.hpp"

namespace cortex_perception::sensor_fusion
{
/// Declares, reads and refreshes the parameters of the sensor_fusion node.
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  /// Re-reads every parameter from the node. Called again whenever one is changed at runtime.
  void update_parameters();

  double max_image_age_seconds{};
  double max_detection_range_m{};
  double min_color_confidence{};

private:
  void declare_parameters();

  rclcpp::Node & node_;
};
}  // namespace cortex_perception::sensor_fusion

#endif  // CORTEX_PERCEPTION__SENSOR_FUSION__PARAMETERS_HPP_
