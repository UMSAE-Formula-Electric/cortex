#ifndef CORTEX_MCU_INTERFACE_THROTTLE_CONTROL_INTERNAL_THROTTLE_CONTROL_NODE_HPP
#define CORTEX_MCU_INTERFACE_THROTTLE_CONTROL_INTERNAL_THROTTLE_CONTROL_NODE_HPP

#include <algorithm>
#include <chrono>
#include <memory>
#include <utility>

#include "can_msgs/msg/frame.hpp"
#include "cortex_interfaces/msg/throttle_command.hpp"
#include "cortex_mcu_interface/can_protocol.hpp"
#include "cortex_mcu_interface/throttle_control/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_mcu_interface::throttle_control::internal
{
/**
 * @brief Implementation of the throttle_control node (drives the Motor and the Brakes).
 *
 * Subscribes   /control/throttle    cortex_interfaces/ThrottleCommand   from mpc
 * Publishes    /to_can_bus          can_msgs/Frame                      to ros2_socketcan
 *
 * A timer sets the pace: one frame is sent at command_rate_hz so the MCU always sees a steady
 * heartbeat. The frame carries the newest command while it is fresh and zero throttle with zero
 * brake once it is older than command_timeout_seconds. Brake wins over throttle when both are
 * requested.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class ThrottleControlNode
{
public:
  ThrottleControlNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("throttle_control", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    can_frame_publisher_{container.template create_publisher<can_msgs::msg::Frame>(
      *node_, cortex_utils::topics::kToCanBus, cortex_utils::qos::can_bus())},
    throttle_command_subscription_{
      container.template create_subscription<cortex_interfaces::msg::ThrottleCommand>(
        *node_, cortex_utils::topics::kControlThrottle, cortex_utils::qos::latest(),
        [this](std::shared_ptr<const cortex_interfaces::msg::ThrottleCommand> throttle_command) {
          latest_command_ = std::move(throttle_command);
          latest_command_received_ = node_->now();
        })},
    send_timer_{container.create_timer(
      *node_,
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>{1.0 / parameters_.command_rate_hz}),
      [this]() { on_send_cycle(); })}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_send_cycle()
  {
    float throttle = 0.0F;
    float brake = 0.0F;
    if (command_is_fresh()) {
      brake = std::clamp(latest_command_->brake, 0.0F, 1.0F);
      throttle = brake > 0.0F ? 0.0F
                              : std::clamp(
                                  latest_command_->throttle, 0.0F,
                                  static_cast<float>(parameters_.max_throttle));
    }

    auto frame = std::make_unique<can_msgs::msg::Frame>(
      can_protocol::encode_throttle_command(throttle, brake));
    frame->header.stamp = node_->now();
    can_frame_publisher_->publish(std::move(frame));
  }

  bool command_is_fresh() const
  {
    return latest_command_ && (node_->now() - latest_command_received_).seconds() <=
                                parameters_.command_timeout_seconds;
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  std::shared_ptr<const cortex_interfaces::msg::ThrottleCommand> latest_command_;
  rclcpp::Time latest_command_received_;

  cortex_utils::PublisherOf<ContainerT, can_msgs::msg::Frame> can_frame_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::ThrottleCommand>
    throttle_command_subscription_;
  cortex_utils::TimerOf<ContainerT> send_timer_;
};

}  // namespace cortex_mcu_interface::throttle_control::internal

#endif  // CORTEX_MCU_INTERFACE_THROTTLE_CONTROL_INTERNAL_THROTTLE_CONTROL_NODE_HPP
