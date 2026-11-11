#ifndef CORTEX_UTILS__CONTAINER_HPP_
#define CORTEX_UTILS__CONTAINER_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace cortex_utils
{
/**
 * @brief Creates the ROS entities (publishers, subscriptions, timers) a node asks for.
 *
 * Node implementations never call the rclcpp factory functions themselves. They are templates
 * on a container type and ask the container instead:
 *
 *   - on the car the container is this class, a zero-cost pass-through to rclcpp;
 *   - in unit tests it is cortex_utils::testing::TestContainer, which hands back fakes so a test
 *     can push messages into a node and read what it published without a running ROS graph.
 *
 * The swap happens at compile time, so there is no virtual call on the publish path.
 */
class Container
{
public:
  template <class MessageT>
  using Publisher = std::shared_ptr<rclcpp::Publisher<MessageT>>;

  template <class MessageT>
  using Subscription = std::shared_ptr<rclcpp::Subscription<MessageT>>;

  using Timer = std::shared_ptr<rclcpp::TimerBase>;

  template <class MessageT>
  Publisher<MessageT> create_publisher(
    rclcpp::Node & node, const std::string & topic, const rclcpp::QoS & qos) const
  {
    rclcpp::PublisherOptions options;
    options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
    return node.create_publisher<MessageT>(topic, qos, options);
  }

  /**
   * @param callback  Invoked for every message. Take `std::shared_ptr<const MessageT>` to read a
   *                  message without copying it, or `std::unique_ptr<MessageT>` to take ownership
   *                  and modify it in place.
   */
  template <class MessageT, class CallbackT>
  Subscription<MessageT> create_subscription(
    rclcpp::Node & node, const std::string & topic, const rclcpp::QoS & qos,
    CallbackT && callback) const
  {
    rclcpp::SubscriptionOptions options;
    options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
    return node.create_subscription<MessageT>(
      topic, qos, std::forward<CallbackT>(callback), options);
  }

  /// The timer follows the node clock, so it also works with simulated time and bag replay.
  template <class CallbackT>
  Timer create_timer(
    rclcpp::Node & node, std::chrono::nanoseconds period, CallbackT && callback) const
  {
    return rclcpp::create_timer(
      &node, node.get_clock(), rclcpp::Duration(period), std::forward<CallbackT>(callback));
  }
};

/// The publisher type a given container produces for MessageT. Use for node member variables.
template <class ContainerT, class MessageT>
using PublisherOf = typename ContainerT::template Publisher<MessageT>;

/// The subscription type a given container produces for MessageT. Use for node member variables.
template <class ContainerT, class MessageT>
using SubscriptionOf = typename ContainerT::template Subscription<MessageT>;

/// The timer type a given container produces. Use for node member variables.
template <class ContainerT>
using TimerOf = typename ContainerT::Timer;

}  // namespace cortex_utils

#endif  // CORTEX_UTILS__CONTAINER_HPP_
