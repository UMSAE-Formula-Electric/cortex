#include "cortex_control/mpc/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_control::mpc
{
namespace
{
constexpr char kControlRateName[] = "control_rate_hz";
constexpr char kHorizonStepsName[] = "horizon_steps";
constexpr char kTargetSpeedName[] = "target_speed_mps";
constexpr char kMaxSteeringAngleName[] = "max_steering_angle_rad";
}  // namespace

Parameters::Parameters(rclcpp::Node & node) : node_{node}
{
  declare_parameters();
  update_parameters();
}

void Parameters::declare_parameters()
{
  cortex_utils::declare_parameter(
    node_, kControlRateName, 50.0,
    "How often steering and throttle commands are computed and published [Hz]. Read at startup.",
    cortex_utils::ParameterRange{1.0, 1000.0});

  cortex_utils::declare_parameter(
    node_, kHorizonStepsName, 20, "Number of steps in the prediction horizon.",
    cortex_utils::ParameterRange{1.0, 500.0});

  cortex_utils::declare_parameter(
    node_, kTargetSpeedName, 3.0, "Speed the controller tries to hold along the path [m/s].",
    cortex_utils::ParameterRange{0.0, 40.0});

  cortex_utils::declare_parameter(
    node_, kMaxSteeringAngleName, 0.4,
    "Largest steering angle the controller may command in either direction [rad].",
    cortex_utils::ParameterRange{0.0, 1.0});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kControlRateName, control_rate_hz);
  node_.get_parameter(kHorizonStepsName, horizon_steps);
  node_.get_parameter(kTargetSpeedName, target_speed_mps);
  node_.get_parameter(kMaxSteeringAngleName, max_steering_angle_rad);
}

}  // namespace cortex_control::mpc
