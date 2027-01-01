#include "cortex_perception/sensor_fusion/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_perception::sensor_fusion
{
namespace
{
constexpr char kMaxImageAgeSecondsName[] = "max_image_age_seconds";
constexpr char kMaxDetectionRangeName[] = "max_detection_range_m";
constexpr char kMinColorConfidenceName[] = "min_color_confidence";
constexpr char kMinGroundZName[] = "min_ground_z";
}  // namespace

Parameters::Parameters(rclcpp::Node & node) : node_{node}
{
  declare_parameters();
  update_parameters();
}

void Parameters::declare_parameters()
{
  cortex_utils::declare_parameter(
    node_, kMaxImageAgeSecondsName, 0.05,
    "Largest time difference between a camera image and a point cloud for the two to be fused. "
    "Older images are ignored and the point cloud is processed on its own.",
    cortex_utils::ParameterRange{0.0, 1.0});

  cortex_utils::declare_parameter(
    node_, kMaxDetectionRangeName, 25.0,
    "Cones farther from the car than this distance are not reported [m].",
    cortex_utils::ParameterRange{1.0, 200.0});

  cortex_utils::declare_parameter(
    node_, kMinColorConfidenceName, 0.5,
    "Cones whose color confidence is below this value are reported with an unknown color.",
    cortex_utils::ParameterRange{0.0, 1.0});

  cortex_utils::declare_parameter(
    node_, kMinGroundZName, -0.5,
    "Points with a z value below this threshold (in the LiDAR frame) are dropped as ground [m].",
    cortex_utils::ParameterRange{-5.0, 5.0});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kMaxImageAgeSecondsName, max_image_age_seconds);
  node_.get_parameter(kMaxDetectionRangeName, max_detection_range_m);
  node_.get_parameter(kMinColorConfidenceName, min_color_confidence);
  node_.get_parameter(kMinGroundZName, min_ground_z);
}

}  // namespace cortex_perception::sensor_fusion
