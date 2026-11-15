#ifndef CORTEX_MCU_INTERFACE_CAN_PROTOCOL_HPP
#define CORTEX_MCU_INTERFACE_CAN_PROTOCOL_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "can_msgs/msg/frame.hpp"

/**
 * @file
 * @brief Layout of the CAN frames exchanged between the Jetson and the vehicle MCUs.
 *
 * TODO(firmware): every ID and scale factor below is a placeholder so the pipeline runs end to
 * end. Replace them with the values from the team DBC. This header is the only place in the
 * stack that knows the CAN layout.
 *
 * All signals are little-endian signed 16-bit integers ("counts") packed back to back.
 */
namespace cortex_mcu_interface::can_protocol
{
// Sensor frames, MCU to Jetson.
inline constexpr std::uint32_t kSteeringAngleId = 0x300;       // angle
inline constexpr std::uint32_t kWheelSpeedsId = 0x301;         // front left, front right, rear
                                                               // left, rear right
inline constexpr std::uint32_t kImuAccelerationId = 0x302;     // x, y, z
inline constexpr std::uint32_t kImuAngularVelocityId = 0x303;  // x, y, z

// Command frames, Jetson to MCU.
inline constexpr std::uint32_t kSteeringCommandId = 0x310;  // angle, angle velocity
inline constexpr std::uint32_t kThrottleCommandId = 0x311;  // throttle, brake

inline constexpr float kSteeringAngleScale = 1.0e-4F;    // [rad] per count
inline constexpr float kSteeringRateScale = 1.0e-3F;     // [rad/s] per count
inline constexpr float kWheelSpeedScale = 1.0e-2F;       // [rad/s] per count
inline constexpr float kAccelerationScale = 1.0e-3F;     // [m/s^2] per count
inline constexpr float kAngularVelocityScale = 1.0e-3F;  // [rad/s] per count
inline constexpr float kPedalScale = 1.0e-4F;            // fraction of full scale per count

using FrameData = std::array<std::uint8_t, 8>;

inline std::int16_t read_int16(const FrameData & data, std::size_t signal_index)
{
  std::size_t offset = 2 * signal_index;
  return static_cast<std::int16_t>(
    static_cast<std::uint16_t>(data[offset]) | static_cast<std::uint16_t>(data[offset + 1] << 8));
}

inline void write_int16(FrameData & data, std::size_t signal_index, std::int16_t counts)
{
  std::size_t offset = 2 * signal_index;
  auto raw = static_cast<std::uint16_t>(counts);
  data[offset] = static_cast<std::uint8_t>(raw & 0xFFU);
  data[offset + 1] = static_cast<std::uint8_t>(raw >> 8);
}

/// Converts a physical value to counts, saturating at the limits of a 16-bit signal.
inline std::int16_t to_counts(float value, float scale)
{
  float counts = std::round(value / scale);
  return static_cast<std::int16_t>(std::clamp(
    counts, static_cast<float>(std::numeric_limits<std::int16_t>::min()),
    static_cast<float>(std::numeric_limits<std::int16_t>::max())));
}

inline float from_counts(std::int16_t counts, float scale)
{
  return static_cast<float>(counts) * scale;
}

/// @return Steering angle at the road wheels [rad].
inline float decode_steering_angle(const can_msgs::msg::Frame & frame)
{
  return from_counts(read_int16(frame.data, 0), kSteeringAngleScale);
}

/// @return Wheel speeds [rad/s] in the order front left, front right, rear left, rear right.
inline std::array<float, 4> decode_wheel_speeds(const can_msgs::msg::Frame & frame)
{
  return {
    from_counts(read_int16(frame.data, 0), kWheelSpeedScale),
    from_counts(read_int16(frame.data, 1), kWheelSpeedScale),
    from_counts(read_int16(frame.data, 2), kWheelSpeedScale),
    from_counts(read_int16(frame.data, 3), kWheelSpeedScale)};
}

/// @return The x, y, z signals of an IMU frame scaled to physical units.
inline std::array<float, 3> decode_vector(const can_msgs::msg::Frame & frame, float scale)
{
  return {
    from_counts(read_int16(frame.data, 0), scale), from_counts(read_int16(frame.data, 1), scale),
    from_counts(read_int16(frame.data, 2), scale)};
}

inline can_msgs::msg::Frame encode_steering_command(float angle_rad, float angle_velocity_rad_s)
{
  can_msgs::msg::Frame frame;
  frame.id = kSteeringCommandId;
  frame.dlc = 4;
  write_int16(frame.data, 0, to_counts(angle_rad, kSteeringAngleScale));
  write_int16(frame.data, 1, to_counts(angle_velocity_rad_s, kSteeringRateScale));
  return frame;
}

inline can_msgs::msg::Frame encode_throttle_command(float throttle, float brake)
{
  can_msgs::msg::Frame frame;
  frame.id = kThrottleCommandId;
  frame.dlc = 4;
  write_int16(frame.data, 0, to_counts(throttle, kPedalScale));
  write_int16(frame.data, 1, to_counts(brake, kPedalScale));
  return frame;
}

}  // namespace cortex_mcu_interface::can_protocol

#endif  // CORTEX_MCU_INTERFACE_CAN_PROTOCOL_HPP
