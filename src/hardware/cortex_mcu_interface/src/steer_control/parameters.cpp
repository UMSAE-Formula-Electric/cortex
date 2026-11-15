#include "cortex_mcu_interface/steer_control/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_mcu_interface::steer_control
{
namespace
{
constexpr char kCommandRateName[] = "command_rate_hz";
constexpr char kCommandTimeoutName[] = "command_timeout_seconds";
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
    node_, kCommandRateName, 100.0,
    "How often the steering frame is sent on the CAN bus [Hz]. Read at startup.",
    cortex_utils::ParameterRange{1.0, 1000.0});

  cortex_utils::declare_parameter(
    node_, kCommandTimeoutName, 0.1,
    "If no /control/steer message arrives for this long, steering frames stop being sent and "
    "the actuator's own watchdog takes over [s].",
    cortex_utils::ParameterRange{0.0, 5.0});

  cortex_utils::declare_parameter(
    node_, kMaxSteeringAngleName, 0.4,
    "Commanded steering angles are limited to plus or minus this value [rad].",
    cortex_utils::ParameterRange{0.0, 1.0});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kCommandRateName, command_rate_hz);
  node_.get_parameter(kCommandTimeoutName, command_timeout_seconds);
  node_.get_parameter(kMaxSteeringAngleName, max_steering_angle_rad);
}

}  // namespace cortex_mcu_interface::steer_control
