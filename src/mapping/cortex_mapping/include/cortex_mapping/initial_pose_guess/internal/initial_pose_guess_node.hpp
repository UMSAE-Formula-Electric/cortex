#ifndef CORTEX_MAPPING__INITIAL_POSE_GUESS__INTERNAL__INITIAL_POSE_GUESS_NODE_HPP_
#define CORTEX_MAPPING__INITIAL_POSE_GUESS__INTERNAL__INITIAL_POSE_GUESS_NODE_HPP_

#include <memory>
#include <utility>

#include "cortex_interfaces/msg/cone_array.hpp"
#include "cortex_interfaces/msg/steering_angle.hpp"
#include "cortex_interfaces/msg/wheel_speeds.hpp"
#include "cortex_mapping/initial_pose_guess/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace cortex_mapping::initial_pose_guess::internal
{
/**
 * @brief Implementation of the initial_pose_guess node ("Initial Pose Guess" on the diagram).
 *
 * Subscribes   /odometry/steer     cortex_interfaces/SteeringAngle
 *              /odometry/imu       sensor_msgs/Imu
 *              /odometry/wss       cortex_interfaces/WheelSpeeds
 *              /slam/map/global    cortex_interfaces/ConeArray
 * Publishes    /slam/pose_guess    nav_msgs/Odometry   (odom -> base_link)
 *
 * Wheel speeds set the pace: one pose guess is published per wheel speed message.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class InitialPoseGuessNode
{
public:
  InitialPoseGuessNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("initial_pose_guess", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    pose_guess_publisher_{container.template create_publisher<nav_msgs::msg::Odometry>(
      *node_, cortex_utils::topics::kSlamPoseGuess, cortex_utils::qos::latest())},
    steering_angle_subscription_{
      container.template create_subscription<cortex_interfaces::msg::SteeringAngle>(
        *node_, cortex_utils::topics::kOdometrySteer, cortex_utils::qos::stream(),
        [this](std::shared_ptr<const cortex_interfaces::msg::SteeringAngle> steering_angle) {
          latest_steering_angle_ = std::move(steering_angle);
        })},
    imu_subscription_{container.template create_subscription<sensor_msgs::msg::Imu>(
      *node_, cortex_utils::topics::kOdometryImu, cortex_utils::qos::stream(),
      [this](std::shared_ptr<const sensor_msgs::msg::Imu> imu) { latest_imu_ = std::move(imu); })},
    wheel_speeds_subscription_{
      container.template create_subscription<cortex_interfaces::msg::WheelSpeeds>(
        *node_, cortex_utils::topics::kOdometryWss, cortex_utils::qos::stream(),
        [this](std::shared_ptr<const cortex_interfaces::msg::WheelSpeeds> wheel_speeds) {
          on_wheel_speeds(*wheel_speeds);
        })},
    global_map_subscription_{
      container.template create_subscription<cortex_interfaces::msg::ConeArray>(
        *node_, cortex_utils::topics::kSlamMapGlobal, cortex_utils::qos::latest(),
        [this](std::shared_ptr<const cortex_interfaces::msg::ConeArray> global_map) {
          latest_global_map_ = std::move(global_map);
        })}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_wheel_speeds(const cortex_interfaces::msg::WheelSpeeds & wheel_speeds)
  {
    auto pose_guess = std::make_unique<nav_msgs::msg::Odometry>();
    pose_guess->header.stamp = wheel_speeds.header.stamp;
    pose_guess->header.frame_id = cortex_utils::frames::kOdom;
    pose_guess->child_frame_id = cortex_utils::frames::kBaseLink;

    pose_guess->twist.twist.linear.x = ground_speed(wheel_speeds);
    if (latest_imu_) {
      pose_guess->twist.twist.angular.z = latest_imu_->angular_velocity.z;
    }
    pose_guess->pose.pose.orientation.w = 1.0;
    estimate_pose(*pose_guess);

    pose_guess_publisher_->publish(std::move(pose_guess));
  }

  /// @return Forward speed of the car [m/s], taken as the mean of the four wheels.
  double ground_speed(const cortex_interfaces::msg::WheelSpeeds & wheel_speeds) const
  {
    const double mean_wheel_speed = 0.25 * (static_cast<double>(wheel_speeds.front_left) +
                                            wheel_speeds.front_right + wheel_speeds.rear_left +
                                            wheel_speeds.rear_right);
    return mean_wheel_speed * parameters_.wheel_radius_m;
  }

  /**
   * @brief Fills in the pose of the car in the odom frame.
   *
   * TODO(mapping): this is the function to fill in. The twist is already set from the wheel
   * speeds and the IMU yaw rate. A typical first version integrates it over time (dead
   * reckoning). A later version runs a filter (robot_localization's EKF is the usual starting
   * point) that also uses latest_steering_angle_, the IMU accelerations and, once the track is
   * mapped, latest_global_map_ to cancel drift.
   *
   * @param pose_guess  In: header and twist. Out: pose.pose and both covariances.
   */
  void estimate_pose([[maybe_unused]] nav_msgs::msg::Odometry & pose_guess) const
  {
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  std::shared_ptr<const cortex_interfaces::msg::SteeringAngle> latest_steering_angle_;
  std::shared_ptr<const sensor_msgs::msg::Imu> latest_imu_;
  std::shared_ptr<const cortex_interfaces::msg::ConeArray> latest_global_map_;

  cortex_utils::PublisherOf<ContainerT, nav_msgs::msg::Odometry> pose_guess_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::SteeringAngle>
    steering_angle_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, sensor_msgs::msg::Imu> imu_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::WheelSpeeds>
    wheel_speeds_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::ConeArray>
    global_map_subscription_;
};

}  // namespace cortex_mapping::initial_pose_guess::internal

#endif  // CORTEX_MAPPING__INITIAL_POSE_GUESS__INTERNAL__INITIAL_POSE_GUESS_NODE_HPP_
