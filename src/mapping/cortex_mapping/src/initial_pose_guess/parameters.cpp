#include "cortex_mapping/initial_pose_guess/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_mapping::initial_pose_guess
{
namespace
{
constexpr char kWheelRadiusName[] = "wheel_radius_m";
}  // namespace

Parameters::Parameters(rclcpp::Node & node) : node_{node}
{
  declare_parameters();
  update_parameters();
}

void Parameters::declare_parameters()
{
  cortex_utils::declare_parameter(
    node_, kWheelRadiusName, 0.2,
    "Loaded tire radius used to convert wheel speed [rad/s] into ground speed [m/s].",
    cortex_utils::ParameterRange{0.05, 0.5});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kWheelRadiusName, wheel_radius_m);
}

}  // namespace cortex_mapping::initial_pose_guess
