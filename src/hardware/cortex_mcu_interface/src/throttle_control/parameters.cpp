#include "cortex_mcu_interface/throttle_control/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_mcu_interface::throttle_control
{
namespace
{
constexpr char kCommandRateName[] = "command_rate_hz";
constexpr char kCommandTimeoutName[] = "command_timeout_seconds";
constexpr char kMaxThrottleName[] = "max_throttle";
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
    "How often the throttle and brake frame is sent on the CAN bus [Hz]. Read at startup.",
    cortex_utils::ParameterRange{1.0, 1000.0});

  cortex_utils::declare_parameter(
    node_, kCommandTimeoutName, 0.1,
    "If no /control/throttle message arrives for this long, zero throttle and zero brake are "
    "sent instead of the last command [s].",
    cortex_utils::ParameterRange{0.0, 5.0});

  cortex_utils::declare_parameter(
    node_, kMaxThrottleName, 0.2,
    "Upper limit applied to the commanded throttle, as a fraction of the maximum drive torque. "
    "Keep it low until the car has been tested on stands.",
    cortex_utils::ParameterRange{0.0, 1.0});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kCommandRateName, command_rate_hz);
  node_.get_parameter(kCommandTimeoutName, command_timeout_seconds);
  node_.get_parameter(kMaxThrottleName, max_throttle);
}

}  // namespace cortex_mcu_interface::throttle_control
