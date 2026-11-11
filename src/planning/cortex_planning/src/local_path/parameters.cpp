#include "cortex_planning/local_path/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_planning::local_path
{
namespace
{
constexpr char kLookaheadDistanceName[] = "lookahead_distance_m";
constexpr char kPathPointSpacingName[] = "path_point_spacing_m";
}  // namespace

Parameters::Parameters(rclcpp::Node & node) : node_{node}
{
  declare_parameters();
  update_parameters();
}

void Parameters::declare_parameters()
{
  cortex_utils::declare_parameter(
    node_, kLookaheadDistanceName, 10.0, "How far ahead of the car the local path extends [m].",
    cortex_utils::ParameterRange{1.0, 100.0});

  cortex_utils::declare_parameter(
    node_, kPathPointSpacingName, 0.5, "Distance between consecutive poses on the local path [m].",
    cortex_utils::ParameterRange{0.05, 5.0});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kLookaheadDistanceName, lookahead_distance_m);
  node_.get_parameter(kPathPointSpacingName, path_point_spacing_m);
}

}  // namespace cortex_planning::local_path
