#include "cortex_planning/global_path/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_planning::global_path
{
namespace
{
constexpr char kClosureDistanceName[] = "closure_distance_m";
constexpr char kMinLapLengthName[] = "min_lap_length_m";
}  // namespace

Parameters::Parameters(rclcpp::Node & node) : node_{node}
{
  declare_parameters();
  update_parameters();
}

void Parameters::declare_parameters()
{
  cortex_utils::declare_parameter(
    node_, kClosureDistanceName, 2.0,
    "The track counts as closed when the car comes back within this distance of where it "
    "started [m].",
    cortex_utils::ParameterRange{0.1, 20.0});

  cortex_utils::declare_parameter(
    node_, kMinLapLengthName, 50.0,
    "Distance the car must travel before the track is allowed to count as closed [m].",
    cortex_utils::ParameterRange{0.0, 2000.0});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kClosureDistanceName, closure_distance_m);
  node_.get_parameter(kMinLapLengthName, min_lap_length_m);
}

}  // namespace cortex_planning::global_path
