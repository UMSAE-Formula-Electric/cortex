#include "cortex_interfaces/msg/wheel_speeds.hpp"
#include "cortex_mapping/initial_pose_guess/internal/initial_pose_guess_node.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace cortex_mapping::initial_pose_guess
{
namespace
{
using cortex_utils::testing::TestContainer;

class InitialPoseGuessNodeTest : public cortex_utils::testing::RosTest
{
protected:
  TestContainer container_;
  internal::InitialPoseGuessNode<TestContainer> node_{
    container_, rclcpp::NodeOptions().parameter_overrides({{"wheel_radius_m", 0.25}})};
};

TEST_F(InitialPoseGuessNodeTest, TwistComesFromWheelSpeedsAndImuYawRate)
{
  sensor_msgs::msg::Imu imu;
  imu.angular_velocity.z = 0.3;
  container_.subscription<sensor_msgs::msg::Imu>(cortex_utils::topics::kOdometryImu)->deliver(imu);

  cortex_interfaces::msg::WheelSpeeds wheel_speeds;
  wheel_speeds.header.stamp.sec = 7;
  wheel_speeds.front_left = 40.0F;
  wheel_speeds.front_right = 40.0F;
  wheel_speeds.rear_left = 40.0F;
  wheel_speeds.rear_right = 40.0F;
  container_
    .subscription<cortex_interfaces::msg::WheelSpeeds>(cortex_utils::topics::kOdometryWss)
    ->deliver(wheel_speeds);

  const auto pose_guess_publisher =
    container_.publisher<nav_msgs::msg::Odometry>(cortex_utils::topics::kSlamPoseGuess);
  ASSERT_EQ(pose_guess_publisher->message_count(), 1u);
  const auto pose_guess = pose_guess_publisher->last_message();
  EXPECT_EQ(pose_guess->header.stamp.sec, 7);
  EXPECT_EQ(pose_guess->header.frame_id, cortex_utils::frames::kOdom);
  EXPECT_EQ(pose_guess->child_frame_id, cortex_utils::frames::kBaseLink);
  EXPECT_DOUBLE_EQ(pose_guess->twist.twist.linear.x, 10.0);
  EXPECT_DOUBLE_EQ(pose_guess->twist.twist.angular.z, 0.3);
}

}  // namespace
}  // namespace cortex_mapping::initial_pose_guess
