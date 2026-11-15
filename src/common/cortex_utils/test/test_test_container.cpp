#include <memory>
#include <stdexcept>
#include <string>

#include "cortex_utils/container.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "gtest/gtest.h"
#include "std_msgs/msg/string.hpp"

namespace cortex_utils::testing
{
namespace
{
constexpr char kInputTopic[] = "/input";
constexpr char kOutputTopic[] = "/output";

/// Smallest possible node written against the container: repeats what it hears, twice.
template <class ContainerT>
class EchoNode
{
public:
  explicit EchoNode(ContainerT & container)
  : node_{std::make_shared<rclcpp::Node>("echo")},
    output_publisher_{container.template create_publisher<std_msgs::msg::String>(
      *node_, kOutputTopic, qos::latest())},
    input_subscription_{container.template create_subscription<std_msgs::msg::String>(
      *node_, kInputTopic, qos::latest(),
      [this](const std::shared_ptr<const std_msgs::msg::String> & input) {
        latest_input_ = input->data;
      })},
    timer_{container.create_timer(*node_, std::chrono::milliseconds{10}, [this]() {
      auto output = std::make_unique<std_msgs::msg::String>();
      output->data = latest_input_ + latest_input_;
      output_publisher_->publish(std::move(output));
    })}
  {
  }

private:
  std::shared_ptr<rclcpp::Node> node_;
  std::string latest_input_;
  PublisherOf<ContainerT, std_msgs::msg::String> output_publisher_;
  SubscriptionOf<ContainerT, std_msgs::msg::String> input_subscription_;
  TimerOf<ContainerT> timer_;
};

class TestContainerTest : public RosTest
{
};

TEST_F(TestContainerTest, DeliversMessagesAndRecordsPublications)
{
  TestContainer container;
  EchoNode<TestContainer> node{container};
  auto output_publisher = container.publisher<std_msgs::msg::String>(kOutputTopic);

  std_msgs::msg::String input;
  input.data = "ab";
  container.subscription<std_msgs::msg::String>(kInputTopic)->deliver(input);
  EXPECT_EQ(output_publisher->message_count(), 0u);

  container.timer(0)->fire();
  ASSERT_EQ(output_publisher->message_count(), 1u);
  EXPECT_EQ(output_publisher->last_message()->data, "abab");
}

TEST_F(TestContainerTest, CanceledTimerDoesNotFire)
{
  TestContainer container;
  EchoNode<TestContainer> node{container};

  container.timer(0)->cancel();
  container.timer(0)->fire();
  EXPECT_EQ(container.publisher<std_msgs::msg::String>(kOutputTopic)->message_count(), 0u);
}

TEST_F(TestContainerTest, UnknownTopicThrows)
{
  TestContainer container;
  EchoNode<TestContainer> node{container};
  EXPECT_THROW(container.publisher<std_msgs::msg::String>("/missing"), std::out_of_range);
}

TEST_F(TestContainerTest, SameNodeCodeBuildsAgainstTheRealContainer)
{
  Container container;
  EXPECT_NO_THROW(EchoNode<Container>{container});
}

}  // namespace
}  // namespace cortex_utils::testing
