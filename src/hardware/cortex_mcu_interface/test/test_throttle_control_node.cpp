#include <chrono>
#include <thread>

#include "can_msgs/msg/frame.hpp"
#include "cortex_interfaces/msg/throttle_command.hpp"
#include "cortex_mcu_interface/can_protocol.hpp"
#include "cortex_mcu_interface/throttle_control/internal/throttle_control_node.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"

namespace cortex_mcu_interface::throttle_control
{
namespace
{
using cortex_interfaces::msg::ThrottleCommand;
using cortex_utils::testing::TestContainer;

/// Throttle and brake fractions decoded from a frame put on the bus.
struct SentPedals
{
  float throttle;
  float brake;
};

class ThrottleControlNodeTest : public cortex_utils::testing::RosTest
{
protected:
  void command(float throttle, float brake)
  {
    ThrottleCommand throttle_command;
    throttle_command.throttle = throttle;
    throttle_command.brake = brake;
    container_.subscription<ThrottleCommand>(cortex_utils::topics::kControlThrottle)
      ->deliver(throttle_command);
  }

  /// Runs one send cycle and returns what it put on the bus.
  SentPedals send_cycle()
  {
    container_.timer(0)->fire();
    auto frame =
      container_.publisher<can_msgs::msg::Frame>(cortex_utils::topics::kToCanBus)->last_message();
    EXPECT_EQ(frame->id, can_protocol::kThrottleCommandId);
    return {
      can_protocol::from_counts(
        can_protocol::read_int16(frame->data, 0), can_protocol::kPedalScale),
      can_protocol::from_counts(
        can_protocol::read_int16(frame->data, 1), can_protocol::kPedalScale)};
  }

  TestContainer container_;
  internal::ThrottleControlNode<TestContainer> node_{
    container_, rclcpp::NodeOptions().parameter_overrides(
                  {{"max_throttle", 0.3}, {"command_timeout_seconds", 0.05}})};
};

TEST_F(ThrottleControlNodeTest, SendsZeroUntilACommandArrives)
{
  const auto [throttle, brake] = send_cycle();
  EXPECT_FLOAT_EQ(throttle, 0.0F);
  EXPECT_FLOAT_EQ(brake, 0.0F);
}

TEST_F(ThrottleControlNodeTest, FreshCommandIsForwardedAndLimitedToMaxThrottle)
{
  command(0.9F, 0.0F);
  const auto [throttle, brake] = send_cycle();
  EXPECT_NEAR(throttle, 0.3F, 1e-4F);
  EXPECT_FLOAT_EQ(brake, 0.0F);
}

TEST_F(ThrottleControlNodeTest, BrakeWinsOverThrottle)
{
  command(0.2F, 0.5F);
  const auto [throttle, brake] = send_cycle();
  EXPECT_FLOAT_EQ(throttle, 0.0F);
  EXPECT_NEAR(brake, 0.5F, 1e-4F);
}

TEST_F(ThrottleControlNodeTest, StaleCommandFallsBackToZero)
{
  command(0.2F, 0.0F);
  std::this_thread::sleep_for(std::chrono::milliseconds{80});

  const auto [throttle, brake] = send_cycle();
  EXPECT_FLOAT_EQ(throttle, 0.0F);
  EXPECT_FLOAT_EQ(brake, 0.0F);
}

}  // namespace
}  // namespace cortex_mcu_interface::throttle_control
