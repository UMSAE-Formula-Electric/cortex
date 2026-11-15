#include "cortex_mcu_interface/odometry/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_mcu_interface::odometry
{
namespace
{
constexpr char kSteeringAngleOffsetName[] = "steering_angle_offset_rad";
}  // namespace

Parameters::Parameters(rclcpp::Node & node) : node_{node}
{
  declare_parameters();
  update_parameters();
}

void Parameters::declare_parameters()
{
  cortex_utils::declare_parameter(
    node_, kSteeringAngleOffsetName, 0.0,
    "Added to the measured steering angle so that it reads zero when the wheels point straight "
    "ahead [rad].",
    cortex_utils::ParameterRange{-0.5, 0.5});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kSteeringAngleOffsetName, steering_angle_offset_rad);
}

}  // namespace cortex_mcu_interface::odometry
