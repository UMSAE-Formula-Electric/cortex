#include <array>

#include "can_msgs/msg/frame.hpp"
#include "cortex_mcu_interface/can_protocol.hpp"
#include "gtest/gtest.h"

namespace cortex_mcu_interface::can_protocol
{
namespace
{
TEST(CanProtocolTest, SignalsAreLittleEndianSigned16Bit)
{
  FrameData data{};
  write_int16(data, 1, -2);

  EXPECT_EQ(data[2], 0xFE);
  EXPECT_EQ(data[3], 0xFF);
  EXPECT_EQ(read_int16(data, 1), -2);
}

TEST(CanProtocolTest, ValuesBeyondTheSignalRangeSaturate)
{
  EXPECT_EQ(to_counts(100.0F, kSteeringAngleScale), 32767);
  EXPECT_EQ(to_counts(-100.0F, kSteeringAngleScale), -32768);
}

TEST(CanProtocolTest, SteeringCommandSurvivesEncodeAndDecode)
{
  can_msgs::msg::Frame frame = encode_steering_command(-0.25F, 1.5F);

  EXPECT_EQ(frame.id, kSteeringCommandId);
  EXPECT_EQ(frame.dlc, 4);
  EXPECT_NEAR(from_counts(read_int16(frame.data, 0), kSteeringAngleScale), -0.25F, 1e-4F);
  EXPECT_NEAR(from_counts(read_int16(frame.data, 1), kSteeringRateScale), 1.5F, 1e-3F);
}

TEST(CanProtocolTest, WheelSpeedsDecodeInFrontLeftFrontRightRearLeftRearRightOrder)
{
  can_msgs::msg::Frame frame;
  frame.id = kWheelSpeedsId;
  write_int16(frame.data, 0, 100);
  write_int16(frame.data, 1, 200);
  write_int16(frame.data, 2, 300);
  write_int16(frame.data, 3, 400);

  std::array<float, 4> wheel_speeds = decode_wheel_speeds(frame);
  EXPECT_FLOAT_EQ(wheel_speeds[0], 1.0F);
  EXPECT_FLOAT_EQ(wheel_speeds[1], 2.0F);
  EXPECT_FLOAT_EQ(wheel_speeds[2], 3.0F);
  EXPECT_FLOAT_EQ(wheel_speeds[3], 4.0F);
}

}  // namespace
}  // namespace cortex_mcu_interface::can_protocol
