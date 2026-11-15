#include <cstdint>
#include <initializer_list>

#include "can_msgs/msg/frame.hpp"
#include "cortex_interfaces/msg/steering_angle.hpp"
#include "cortex_interfaces/msg/wheel_speeds.hpp"
#include "cortex_mcu_interface/can_protocol.hpp"
#include "cortex_mcu_interface/odometry/internal/odometry_node.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "sensor_msgs/msg/imu.hpp"

namespace cortex_mcu_interface::odometry
{
namespace
{
using cortex_interfaces::msg::SteeringAngle;
using cortex_interfaces::msg::WheelSpeeds;
using cortex_utils::testing::TestContainer;

can_msgs::msg::Frame make_frame(std::uint32_t id, std::initializer_list<std::int16_t> signals)
{
  can_msgs::msg::Frame frame;
  frame.id = id;
  frame.header.stamp.sec = 5;
  std::size_t signal_index = 0;
  for (std::int16_t counts : signals) {
    can_protocol::write_int16(frame.data, signal_index++, counts);
  }
  return frame;
}

class OdometryNodeTest : public cortex_utils::testing::RosTest
{
protected:
  void deliver(const can_msgs::msg::Frame & frame)
  {
    container_.subscription<can_msgs::msg::Frame>(cortex_utils::topics::kFromCanBus)
      ->deliver(frame);
  }

  TestContainer container_;
  internal::OdometryNode<TestContainer> node_{
    container_, rclcpp::NodeOptions().parameter_overrides({{"steering_angle_offset_rad", 0.01}})};
};

TEST_F(OdometryNodeTest, SteeringFrameBecomesSteeringAngleWithOffsetApplied)
{
  deliver(make_frame(can_protocol::kSteeringAngleId, {1000}));

  auto steering_angle =
    container_.publisher<SteeringAngle>(cortex_utils::topics::kOdometrySteer)->last_message();
  ASSERT_NE(steering_angle, nullptr);
  EXPECT_NEAR(steering_angle->angle, 0.11F, 1e-6F);
  EXPECT_EQ(steering_angle->header.stamp.sec, 5);
}

TEST_F(OdometryNodeTest, WheelSpeedFrameBecomesWheelSpeeds)
{
  deliver(make_frame(can_protocol::kWheelSpeedsId, {1000, 1100, 1200, 1300}));

  auto wheel_speeds =
    container_.publisher<WheelSpeeds>(cortex_utils::topics::kOdometryWss)->last_message();
  ASSERT_NE(wheel_speeds, nullptr);
  EXPECT_FLOAT_EQ(wheel_speeds->front_left, 10.0F);
  EXPECT_FLOAT_EQ(wheel_speeds->front_right, 11.0F);
  EXPECT_FLOAT_EQ(wheel_speeds->rear_left, 12.0F);
  EXPECT_FLOAT_EQ(wheel_speeds->rear_right, 13.0F);
}

TEST_F(OdometryNodeTest, ImuIsPublishedOnAngularVelocityWithNewestAcceleration)
{
  auto imu_publisher =
    container_.publisher<sensor_msgs::msg::Imu>(cortex_utils::topics::kOdometryImu);

  deliver(make_frame(can_protocol::kImuAccelerationId, {500, 0, 9810}));
  EXPECT_EQ(imu_publisher->message_count(), 0u);

  deliver(make_frame(can_protocol::kImuAngularVelocityId, {0, 0, 250}));
  ASSERT_EQ(imu_publisher->message_count(), 1u);
  auto imu = imu_publisher->last_message();
  EXPECT_NEAR(imu->linear_acceleration.x, 0.5, 1e-6);
  EXPECT_NEAR(imu->linear_acceleration.z, 9.81, 1e-6);
  EXPECT_NEAR(imu->angular_velocity.z, 0.25, 1e-6);
  EXPECT_DOUBLE_EQ(imu->orientation_covariance[0], -1.0);
}

TEST_F(OdometryNodeTest, UnrelatedFramesAreIgnored)
{
  deliver(make_frame(0x7FF, {1, 2, 3, 4}));

  EXPECT_EQ(
    container_.publisher<SteeringAngle>(cortex_utils::topics::kOdometrySteer)->message_count(), 0u);
  EXPECT_EQ(
    container_.publisher<WheelSpeeds>(cortex_utils::topics::kOdometryWss)->message_count(), 0u);
}

}  // namespace
}  // namespace cortex_mcu_interface::odometry
