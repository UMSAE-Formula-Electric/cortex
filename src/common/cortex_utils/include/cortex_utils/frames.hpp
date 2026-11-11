#ifndef CORTEX_UTILS__FRAMES_HPP_
#define CORTEX_UTILS__FRAMES_HPP_

/**
 * @file
 * @brief Coordinate frame names used in message headers (REP 105: map -> odom -> base_link).
 *
 * All frames follow REP 103: x forward, y left, z up, metres and radians.
 */
namespace cortex_utils::frames
{
inline constexpr char kMap[] = "map";             // fixed to the track, origin at the start pose
inline constexpr char kOdom[] = "odom";           // drifts over time, never jumps
inline constexpr char kBaseLink[] = "base_link";  // rigidly attached to the car
inline constexpr char kImu[] = "imu_link";
}  // namespace cortex_utils::frames

#endif  // CORTEX_UTILS__FRAMES_HPP_
