#ifndef CORTEX_UTILS__TESTING__TEST_CONTAINER_HPP_
#define CORTEX_UTILS__TESTING__TEST_CONTAINER_HPP_

#include <any>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace cortex_utils::testing
{
/// Stands in for rclcpp::Publisher and records everything the node publishes.
template <class MessageT>
class TestPublisher
{
public:
  void publish(std::unique_ptr<MessageT> message)
  {
    const std::scoped_lock lock{mutex_};
    messages_.push_back(std::move(message));
  }

  void publish(const MessageT & message)
  {
    publish(std::make_unique<MessageT>(message));
  }

  std::size_t get_subscription_count() const
  {
    return subscription_count_;
  }

  /// Lets a test pretend nobody is listening, for nodes that skip work in that case.
  void set_subscription_count(std::size_t subscription_count)
  {
    subscription_count_ = subscription_count;
  }

  std::size_t message_count() const
  {
    const std::scoped_lock lock{mutex_};
    return messages_.size();
  }

  /// @return The most recently published message, or nullptr if nothing was published yet.
  std::shared_ptr<const MessageT> last_message() const
  {
    const std::scoped_lock lock{mutex_};
    return messages_.empty() ? nullptr : messages_.back();
  }

  std::vector<std::shared_ptr<const MessageT>> messages() const
  {
    const std::scoped_lock lock{mutex_};
    return messages_;
  }

private:
  mutable std::mutex mutex_;
  std::vector<std::shared_ptr<const MessageT>> messages_;
  std::atomic<std::size_t> subscription_count_{1};
};

/// Stands in for rclcpp::Subscription and lets a test hand messages straight to the node.
template <class MessageT>
class TestSubscription
{
public:
  explicit TestSubscription(std::function<void(std::unique_ptr<MessageT>)> callback)
  : callback_{std::move(callback)}
  {
  }

  /// Runs the node's callback with a copy of the message, as if it had arrived on the topic.
  void deliver(const MessageT & message)
  {
    callback_(std::make_unique<MessageT>(message));
  }

private:
  std::function<void(std::unique_ptr<MessageT>)> callback_;
};

/// Stands in for a ROS timer. It never fires on its own: the test decides when time passes.
class TestTimer
{
public:
  TestTimer(std::chrono::nanoseconds period, std::function<void()> callback)
  : period_{period}, callback_{std::move(callback)}
  {
  }

  /// Runs the node's timer callback once, unless the node has cancelled the timer.
  void fire()
  {
    if (!canceled_) {
      callback_();
    }
  }

  void cancel()
  {
    canceled_ = true;
  }

  void reset()
  {
    canceled_ = false;
  }

  bool is_canceled() const
  {
    return canceled_;
  }

  std::chrono::nanoseconds period() const
  {
    return period_;
  }

private:
  std::chrono::nanoseconds period_;
  std::function<void()> callback_;
  bool canceled_{false};
};

/**
 * @brief Drop-in replacement for cortex_utils::Container that creates fakes instead of ROS
 * entities.
 *
 * Construct a node's internal implementation with a TestContainer, then look up what the node
 * created by topic name:
 *
 *   TestContainer container;
 *   internal::MpcNode<TestContainer> node{container, rclcpp::NodeOptions()};
 *   container.subscription<nav_msgs::msg::Path>("/path/local")->deliver(path);
 *   container.timer(0)->fire();
 *   EXPECT_EQ(container.publisher<SteeringCommand>("/control/steer")->message_count(), 1u);
 */
class TestContainer
{
public:
  template <class MessageT>
  using Publisher = std::shared_ptr<TestPublisher<MessageT>>;

  template <class MessageT>
  using Subscription = std::shared_ptr<TestSubscription<MessageT>>;

  using Timer = std::shared_ptr<TestTimer>;

  template <class MessageT>
  Publisher<MessageT> create_publisher(
    rclcpp::Node &, const std::string & topic, const rclcpp::QoS &)
  {
    auto publisher = std::make_shared<TestPublisher<MessageT>>();
    publishers_[topic] = publisher;
    return publisher;
  }

  template <class MessageT, class CallbackT>
  Subscription<MessageT> create_subscription(
    rclcpp::Node &, const std::string & topic, const rclcpp::QoS &, CallbackT && callback)
  {
    std::function<void(std::unique_ptr<MessageT>)> deliver;
    if constexpr (std::is_invocable_v<CallbackT &, std::unique_ptr<MessageT>>) {
      // Covers callbacks taking std::unique_ptr<MessageT> or std::shared_ptr<const MessageT>.
      deliver = [callback = std::forward<CallbackT>(callback)](
                  std::unique_ptr<MessageT> message) mutable { callback(std::move(message)); };
    } else {
      deliver = [callback = std::forward<CallbackT>(callback)](
                  std::unique_ptr<MessageT> message) mutable { callback(*message); };
    }

    auto subscription = std::make_shared<TestSubscription<MessageT>>(std::move(deliver));
    subscriptions_[topic] = subscription;
    return subscription;
  }

  template <class CallbackT>
  Timer create_timer(rclcpp::Node &, std::chrono::nanoseconds period, CallbackT && callback)
  {
    timers_.push_back(std::make_shared<TestTimer>(period, std::forward<CallbackT>(callback)));
    return timers_.back();
  }

  /// @throws std::out_of_range if the node created no publisher on that topic.
  template <class MessageT>
  Publisher<MessageT> publisher(const std::string & topic) const
  {
    return std::any_cast<Publisher<MessageT>>(publishers_.at(topic));
  }

  /// @throws std::out_of_range if the node created no subscription on that topic.
  template <class MessageT>
  Subscription<MessageT> subscription(const std::string & topic) const
  {
    return std::any_cast<Subscription<MessageT>>(subscriptions_.at(topic));
  }

  /// Timers have no names, so they are looked up in the order the node created them.
  Timer timer(std::size_t creation_index) const
  {
    return timers_.at(creation_index);
  }

private:
  std::unordered_map<std::string, std::any> publishers_;
  std::unordered_map<std::string, std::any> subscriptions_;
  std::vector<Timer> timers_;
};

}  // namespace cortex_utils::testing

#endif  // CORTEX_UTILS__TESTING__TEST_CONTAINER_HPP_
