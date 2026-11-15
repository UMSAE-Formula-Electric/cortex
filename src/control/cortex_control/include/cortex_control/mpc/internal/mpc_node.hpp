#ifndef CORTEX_CONTROL_MPC_INTERNAL_MPC_NODE_HPP
#define CORTEX_CONTROL_MPC_INTERNAL_MPC_NODE_HPP

#include <chrono>
#include <memory>
#include <utility>

#include "cortex_control/mpc/parameters.hpp"
#include "cortex_interfaces/msg/steering_angle.hpp"
#include "cortex_interfaces/msg/steering_command.hpp"
#include "cortex_interfaces/msg/throttle_command.hpp"
#include "cortex_interfaces/msg/wheel_speeds.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace cortex_control::mpc::internal
{
/**
 * @brief Implementation of the mpc node.
 *
 * Subscribes   /path/global        nav_msgs/Path
 *              /path/local         nav_msgs/Path
 *              /odometry/steer     cortex_interfaces/SteeringAngle
 *              /odometry/imu       sensor_msgs/Imu
 *              /odometry/wss       cortex_interfaces/WheelSpeeds
 * Publishes    /control/steer      cortex_interfaces/SteeringCommand
 *              /control/throttle   cortex_interfaces/ThrottleCommand
 *
 * A timer sets the pace: both commands are published at control_rate_hz from the newest inputs,
 * whether or not a new path arrived since the last cycle.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class MpcNode
{
public:
  MpcNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("mpc", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    steering_command_publisher_{
      container.template create_publisher<cortex_interfaces::msg::SteeringCommand>(
        *node_, cortex_utils::topics::kControlSteer, cortex_utils::qos::latest())},
    throttle_command_publisher_{
      container.template create_publisher<cortex_interfaces::msg::ThrottleCommand>(
        *node_, cortex_utils::topics::kControlThrottle, cortex_utils::qos::latest())},
    global_path_subscription_{container.template create_subscription<nav_msgs::msg::Path>(
      *node_, cortex_utils::topics::kPathGlobal, cortex_utils::qos::latest(),
      [this](std::shared_ptr<const nav_msgs::msg::Path> global_path) {
        latest_global_path_ = std::move(global_path);
      })},
    local_path_subscription_{container.template create_subscription<nav_msgs::msg::Path>(
      *node_, cortex_utils::topics::kPathLocal, cortex_utils::qos::latest(),
      [this](std::shared_ptr<const nav_msgs::msg::Path> local_path) {
        latest_local_path_ = std::move(local_path);
      })},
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
          latest_wheel_speeds_ = std::move(wheel_speeds);
        })},
    control_timer_{container.create_timer(
      *node_,
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>{1.0 / parameters_.control_rate_hz}),
      [this]() { on_control_cycle(); })}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_control_cycle()
  {
    auto steering_command = std::make_unique<cortex_interfaces::msg::SteeringCommand>();
    auto throttle_command = std::make_unique<cortex_interfaces::msg::ThrottleCommand>();
    steering_command->header.stamp = node_->now();
    steering_command->header.frame_id = cortex_utils::frames::kBaseLink;
    throttle_command->header = steering_command->header;

    solve(*steering_command, *throttle_command);

    steering_command_publisher_->publish(std::move(steering_command));
    throttle_command_publisher_->publish(std::move(throttle_command));
  }

  /**
   * @brief Computes the steering and throttle commands for this control cycle.
   *
   * TODO(control): this is the function to fill in. Start with pure pursuit on
   * latest_local_path_ plus a speed PI loop toward target_speed_mps, then replace it with the
   * MPC. Use latest_global_path_ once it is non-empty (the track is closed). Every latest_*
   * input is nullptr until its first message arrives, so check before use.
   *
   * @param steering_command  Out: leave untouched to command straight ahead.
   * @param throttle_command  Out: leave untouched to command no drive torque and no brake.
   */
  void solve(
    [[maybe_unused]] cortex_interfaces::msg::SteeringCommand & steering_command,
    [[maybe_unused]] cortex_interfaces::msg::ThrottleCommand & throttle_command) const
  {
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  std::shared_ptr<const nav_msgs::msg::Path> latest_global_path_;
  std::shared_ptr<const nav_msgs::msg::Path> latest_local_path_;
  std::shared_ptr<const cortex_interfaces::msg::SteeringAngle> latest_steering_angle_;
  std::shared_ptr<const sensor_msgs::msg::Imu> latest_imu_;
  std::shared_ptr<const cortex_interfaces::msg::WheelSpeeds> latest_wheel_speeds_;

  cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::SteeringCommand>
    steering_command_publisher_;
  cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::ThrottleCommand>
    throttle_command_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, nav_msgs::msg::Path> global_path_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, nav_msgs::msg::Path> local_path_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::SteeringAngle>
    steering_angle_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, sensor_msgs::msg::Imu> imu_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::WheelSpeeds>
    wheel_speeds_subscription_;
  cortex_utils::TimerOf<ContainerT> control_timer_;
};

}  // namespace cortex_control::mpc::internal

#endif  // CORTEX_CONTROL_MPC_INTERNAL_MPC_NODE_HPP
