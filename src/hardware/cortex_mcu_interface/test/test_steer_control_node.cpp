#include <chrono>
#include <thread>

#include "can_msgs/msg/frame.hpp"
#include "cortex_interfaces/msg/steering_command.hpp"
#include "cortex_mcu_interface/can_protocol.hpp"
#include "cortex_mcu_interface/steer_control/internal/steer_control_node.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"

namespace cortex_mcu_interface::steer_control
{
namespace
{
using cortex_interfaces::msg::SteeringCommand;
using cortex_utils::testing::TestContainer;

class SteerControlNodeTest : public cortex_utils::testing::RosTest
{
protected:
  void command(float angle)
  {
    SteeringCommand steering_command;
    steering_command.angle = angle;
    container_.subscription<SteeringCommand>(cortex_utils::topics::kControlSteer)
      ->deliver(steering_command);
  }

  TestContainer container_;
  internal::SteerControlNode<TestContainer> node_{
    container_, rclcpp::NodeOptions().parameter_overrides(
                  {{"max_steering_angle_rad", 0.3}, {"command_timeout_seconds", 0.05}})};
};

TEST_F(SteerControlNodeTest, SendsNothingUntilACommandArrives)
{
  container_.timer(0)->fire();
  EXPECT_EQ(
    container_.publisher<can_msgs::msg::Frame>(cortex_utils::topics::kToCanBus)->message_count(),
    0u);
}

TEST_F(SteerControlNodeTest, FreshCommandIsForwardedAndLimitedToMaxAngle)
{
  command(-0.9F);
  container_.timer(0)->fire();

  auto frame =
    container_.publisher<can_msgs::msg::Frame>(cortex_utils::topics::kToCanBus)->last_message();
  ASSERT_NE(frame, nullptr);
  EXPECT_EQ(frame->id, can_protocol::kSteeringCommandId);
  EXPECT_NEAR(
    can_protocol::from_counts(
      can_protocol::read_int16(frame->data, 0), can_protocol::kSteeringAngleScale),
    -0.3F, 1e-4F);
}

TEST_F(SteerControlNodeTest, StopsSendingOnceTheCommandIsStale)
{
  command(0.1F);
  std::this_thread::sleep_for(std::chrono::milliseconds{80});
  container_.timer(0)->fire();

  EXPECT_EQ(
    container_.publisher<can_msgs::msg::Frame>(cortex_utils::topics::kToCanBus)->message_count(),
    0u);
}

}  // namespace
}  // namespace cortex_mcu_interface::steer_control
