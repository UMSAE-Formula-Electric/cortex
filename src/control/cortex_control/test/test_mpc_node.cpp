#include <chrono>

#include "cortex_control/mpc/internal/mpc_node.hpp"
#include "cortex_interfaces/msg/steering_command.hpp"
#include "cortex_interfaces/msg/throttle_command.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"

namespace cortex_control::mpc
{
namespace
{
using cortex_interfaces::msg::SteeringCommand;
using cortex_interfaces::msg::ThrottleCommand;
using cortex_utils::testing::TestContainer;

class MpcNodeTest : public cortex_utils::testing::RosTest
{
protected:
  TestContainer container_;
  internal::MpcNode<TestContainer> node_{
    container_, rclcpp::NodeOptions().parameter_overrides({{"control_rate_hz", 100.0}})};
};

TEST_F(MpcNodeTest, ControlTimerRunsAtTheConfiguredRate)
{
  EXPECT_EQ(container_.timer(0)->period(), std::chrono::milliseconds{10});
}

TEST_F(MpcNodeTest, EachControlCyclePublishesBothCommandsWithTheSameStamp)
{
  container_.timer(0)->fire();

  auto steering_command =
    container_.publisher<SteeringCommand>(cortex_utils::topics::kControlSteer)->last_message();
  auto throttle_command =
    container_.publisher<ThrottleCommand>(cortex_utils::topics::kControlThrottle)->last_message();
  ASSERT_NE(steering_command, nullptr);
  ASSERT_NE(throttle_command, nullptr);
  EXPECT_EQ(steering_command->header.stamp, throttle_command->header.stamp);
}

TEST_F(MpcNodeTest, CommandsAreSafeBeforeAnyInputArrives)
{
  container_.timer(0)->fire();

  auto steering_command =
    container_.publisher<SteeringCommand>(cortex_utils::topics::kControlSteer)->last_message();
  auto throttle_command =
    container_.publisher<ThrottleCommand>(cortex_utils::topics::kControlThrottle)->last_message();
  EXPECT_FLOAT_EQ(steering_command->angle, 0.0F);
  EXPECT_FLOAT_EQ(throttle_command->throttle, 0.0F);
  EXPECT_FLOAT_EQ(throttle_command->brake, 0.0F);
}

}  // namespace
}  // namespace cortex_control::mpc
