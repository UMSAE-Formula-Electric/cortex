#ifndef CORTEX_UTILS__TOPICS_HPP_
#define CORTEX_UTILS__TOPICS_HPP_

/**
 * @file
 * @brief Every topic in the pipeline. One constant per arrow on the software pipeline diagram.
 *
 * Nodes never spell a topic name themselves. They use these constants, so this file and
 * docs/architecture.md are the only two places that change when the diagram changes.
 */
namespace cortex_utils::topics
{
// camera_ws and lidar_ws into perception_ws
inline constexpr char kCameraImage[] = "/color/image_raw";  // sensor_msgs/Image
inline constexpr char kLidarPoints[] = "/rslidar_points";   // sensor_msgs/PointCloud2

// perception_ws into slam_ws
inline constexpr char kPerceptionCones[] = "/perception/cones";  // cortex_interfaces/ConeArray

// CAN bus, bridged to ROS by ros2_socketcan
inline constexpr char kFromCanBus[] = "/from_can_bus";  // can_msgs/Frame
inline constexpr char kToCanBus[] = "/to_can_bus";      // can_msgs/Frame

// MCU Interface (odometry) into slam_ws and pnc_ws
inline constexpr char kOdometrySteer[] = "/odometry/steer";  // cortex_interfaces/SteeringAngle
inline constexpr char kOdometryImu[] = "/odometry/imu";      // sensor_msgs/Imu
inline constexpr char kOdometryWss[] = "/odometry/wss";      // cortex_interfaces/WheelSpeeds

// slam_ws
inline constexpr char kSlamMapGlobal[] = "/slam/map/global";  // cortex_interfaces/ConeArray
inline constexpr char kSlamMapLocal[] = "/slam/map/local";    // cortex_interfaces/ConeArray
inline constexpr char kSlamState[] = "/slam/state";           // nav_msgs/Odometry
inline constexpr char kSlamPoseGuess[] = "/slam/pose_guess";  // nav_msgs/Odometry

// pnc_ws
inline constexpr char kPathGlobal[] = "/path/global";      // nav_msgs/Path
inline constexpr char kPathLocal[] = "/path/local";        // nav_msgs/Path
inline constexpr char kPathFinished[] = "/path/finished";  // std_msgs/Bool

// pnc_ws (mpc) into MCU Interface
inline constexpr char kControlSteer[] = "/control/steer";        // cortex_interfaces/SteeringCommand
inline constexpr char kControlThrottle[] = "/control/throttle";  // cortex_interfaces/ThrottleCommand
}  // namespace cortex_utils::topics

#endif  // CORTEX_UTILS__TOPICS_HPP_
