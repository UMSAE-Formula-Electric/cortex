#ifndef CORTEX_UTILS__QOS_HPP_
#define CORTEX_UTILS__QOS_HPP_

#include "rclcpp/qos.hpp"

/**
 * @file
 * @brief The four quality-of-service profiles used in the pipeline, named by intent.
 *
 * Every profile can be overridden per topic from a parameter file without recompiling, for
 * example `qos_overrides./perception/cones.publisher.depth: 5`.
 */
namespace cortex_utils::qos
{
/// Large sensor frames (images, point clouds): keep only the newest frame, never retransmit.
inline rclcpp::QoS sensor_data()
{
  return rclcpp::SensorDataQoS().keep_last(1);
}

/// Small high-rate signals where every sample counts (IMU, wheel speeds, steering angle).
inline rclcpp::QoS stream()
{
  return rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
}

/// State where only the newest value matters (maps, paths, vehicle state, actuator commands).
inline rclcpp::QoS latest()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
}

/// Raw CAN frames: bursty and lossless. Matches the profile used by ros2_socketcan.
inline rclcpp::QoS can_bus()
{
  return rclcpp::QoS(rclcpp::KeepLast(500)).reliable();
}
}  // namespace cortex_utils::qos

#endif  // CORTEX_UTILS__QOS_HPP_
