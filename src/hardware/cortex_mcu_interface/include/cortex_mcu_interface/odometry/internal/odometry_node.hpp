#ifndef CORTEX_MCU_INTERFACE_ODOMETRY_INTERNAL_ODOMETRY_NODE_HPP
#define CORTEX_MCU_INTERFACE_ODOMETRY_INTERNAL_ODOMETRY_NODE_HPP

#include <array>
#include <memory>
#include <utility>

#include "can_msgs/msg/frame.hpp"
#include "cortex_interfaces/msg/steering_angle.hpp"
#include "cortex_interfaces/msg/wheel_speeds.hpp"
#include "cortex_mcu_interface/can_protocol.hpp"
#include "cortex_mcu_interface/odometry/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace cortex_mcu_interface::odometry::internal
{
/**
 * @brief Implementation of the odometry node.
 *
 * Subscribes   /from_can_bus       can_msgs/Frame                    from ros2_socketcan
 * Publishes    /odometry/steer     cortex_interfaces/SteeringAngle
 *              /odometry/imu       sensor_msgs/Imu
 *              /odometry/wss       cortex_interfaces/WheelSpeeds
 *
 * Each sensor frame on the bus becomes one message, stamped with the time the frame was
 * received. The IMU sends acceleration and angular velocity in separate frames, so an Imu
 * message is published on every angular velocity frame together with the newest acceleration.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class OdometryNode
{
public:
  OdometryNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("odometry", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    steering_angle_publisher_{
      container.template create_publisher<cortex_interfaces::msg::SteeringAngle>(
        *node_, cortex_utils::topics::kOdometrySteer, cortex_utils::qos::stream())},
    imu_publisher_{container.template create_publisher<sensor_msgs::msg::Imu>(
      *node_, cortex_utils::topics::kOdometryImu, cortex_utils::qos::stream())},
    wheel_speeds_publisher_{
      container.template create_publisher<cortex_interfaces::msg::WheelSpeeds>(
        *node_, cortex_utils::topics::kOdometryWss, cortex_utils::qos::stream())},
    can_frame_subscription_{container.template create_subscription<can_msgs::msg::Frame>(
      *node_, cortex_utils::topics::kFromCanBus, cortex_utils::qos::can_bus(),
      [this](const std::shared_ptr<const can_msgs::msg::Frame> & frame) { on_can_frame(*frame); })}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_can_frame(const can_msgs::msg::Frame & frame)
  {
    switch (frame.id) {
      case can_protocol::kSteeringAngleId:
        publish_steering_angle(frame);
        break;
      case can_protocol::kWheelSpeedsId:
        publish_wheel_speeds(frame);
        break;
      case can_protocol::kImuAccelerationId:
        latest_acceleration_ = can_protocol::decode_vector(frame, can_protocol::kAccelerationScale);
        break;
      case can_protocol::kImuAngularVelocityId:
        publish_imu(frame);
        break;
      default:
        break;
    }
  }

  void publish_steering_angle(const can_msgs::msg::Frame & frame)
  {
    auto steering_angle = std::make_unique<cortex_interfaces::msg::SteeringAngle>();
    steering_angle->header.stamp = frame.header.stamp;
    steering_angle->header.frame_id = cortex_utils::frames::kBaseLink;
    steering_angle->angle = can_protocol::decode_steering_angle(frame) +
                            static_cast<float>(parameters_.steering_angle_offset_rad);
    steering_angle_publisher_->publish(std::move(steering_angle));
  }

  void publish_wheel_speeds(const can_msgs::msg::Frame & frame)
  {
    std::array<float, 4> speeds = can_protocol::decode_wheel_speeds(frame);
    auto wheel_speeds = std::make_unique<cortex_interfaces::msg::WheelSpeeds>();
    wheel_speeds->header.stamp = frame.header.stamp;
    wheel_speeds->header.frame_id = cortex_utils::frames::kBaseLink;
    wheel_speeds->front_left = speeds[0];
    wheel_speeds->front_right = speeds[1];
    wheel_speeds->rear_left = speeds[2];
    wheel_speeds->rear_right = speeds[3];
    wheel_speeds_publisher_->publish(std::move(wheel_speeds));
  }

  void publish_imu(const can_msgs::msg::Frame & angular_velocity_frame)
  {
    std::array<float, 3> angular_velocity =
      can_protocol::decode_vector(angular_velocity_frame, can_protocol::kAngularVelocityScale);

    auto imu = std::make_unique<sensor_msgs::msg::Imu>();
    imu->header.stamp = angular_velocity_frame.header.stamp;
    imu->header.frame_id = cortex_utils::frames::kImu;
    imu->angular_velocity.x = angular_velocity[0];
    imu->angular_velocity.y = angular_velocity[1];
    imu->angular_velocity.z = angular_velocity[2];
    imu->linear_acceleration.x = latest_acceleration_[0];
    imu->linear_acceleration.y = latest_acceleration_[1];
    imu->linear_acceleration.z = latest_acceleration_[2];
    // sensor_msgs/Imu convention: -1 in the first element means "no orientation estimate".
    imu->orientation_covariance[0] = -1.0;
    imu_publisher_->publish(std::move(imu));
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  std::array<float, 3> latest_acceleration_{};

  cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::SteeringAngle>
    steering_angle_publisher_;
  cortex_utils::PublisherOf<ContainerT, sensor_msgs::msg::Imu> imu_publisher_;
  cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::WheelSpeeds>
    wheel_speeds_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, can_msgs::msg::Frame> can_frame_subscription_;
};

}  // namespace cortex_mcu_interface::odometry::internal

#endif  // CORTEX_MCU_INTERFACE_ODOMETRY_INTERNAL_ODOMETRY_NODE_HPP
