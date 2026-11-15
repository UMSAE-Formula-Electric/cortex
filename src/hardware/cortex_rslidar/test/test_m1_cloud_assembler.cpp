#include <cstdint>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "cortex_rslidar/rslidar_driver/m1_cloud_assembler.hpp"
#include "cortex_rslidar/rslidar_driver/m1_protocol.hpp"
#include "gtest/gtest.h"
#include "m1_test_packet.hpp"

namespace cortex_rslidar::rslidar_driver
{
namespace
{
using testing::make_packet;
using testing::point_at;
using testing::TestPoint;
using testing::TestReturn;

builtin_interfaces::msg::Time receive_time(std::int32_t seconds)
{
  builtin_interfaces::msg::Time time;
  time.sec = seconds;
  return time;
}

/// Feeds the packets of one scan, then the first packet of the next scan to flush it.
std::unique_ptr<sensor_msgs::msg::PointCloud2> assemble_scan(
  M1CloudAssembler & assembler, const std::vector<std::vector<std::uint8_t>> & packets)
{
  for (const std::vector<std::uint8_t> & packet : packets) {
    EXPECT_EQ(assembler.add_packet(packet, receive_time(1)), nullptr);
  }
  return assembler.add_packet(make_packet(1, {}), receive_time(2));
}

TEST(M1CloudAssemblerTest, ReturnStraightAheadLandsOnTheXAxis)
{
  M1CloudAssembler assembler{AssemblerSettings{}};
  auto cloud = assemble_scan(assembler, {make_packet(200, {{0, 0, 10.0, 0.0, 0.0, 77}})});

  ASSERT_NE(cloud, nullptr);
  ASSERT_EQ(cloud->width, 1u);
  TestPoint point = point_at(*cloud, 0);
  EXPECT_NEAR(point.x, 10.0F, 1e-4F);
  EXPECT_NEAR(point.y, 0.0F, 1e-4F);
  EXPECT_NEAR(point.z, 0.0F, 1e-4F);
  EXPECT_FLOAT_EQ(point.intensity, 77.0F);
}

TEST(M1CloudAssemblerTest, YawTurnsLeftAndPitchTiltsUp)
{
  M1CloudAssembler assembler{AssemblerSettings{}};
  auto cloud = assemble_scan(
    assembler, {make_packet(200, {{3, 2, 10.0, 10.0, 30.0, 1}, {24, 4, 20.0, -5.0, -45.0, 2}})});

  ASSERT_NE(cloud, nullptr);
  ASSERT_EQ(cloud->width, 2u);

  TestPoint up_left = point_at(*cloud, 0);
  EXPECT_NEAR(up_left.x, 8.5287F, 1e-3F);
  EXPECT_NEAR(up_left.y, 4.9240F, 1e-3F);
  EXPECT_NEAR(up_left.z, 1.7365F, 1e-3F);

  TestPoint down_right = point_at(*cloud, 1);
  EXPECT_NEAR(down_right.x, 14.0883F, 1e-3F);
  EXPECT_NEAR(down_right.y, -14.0883F, 1e-3F);
  EXPECT_NEAR(down_right.z, -1.7431F, 1e-3F);
}

TEST(M1CloudAssemblerTest, CloudIsCompleteWhenTheSequenceNumberWrapsAround)
{
  M1CloudAssembler assembler{AssemblerSettings{}};
  std::vector<TestReturn> one_return{{0, 0, 5.0, 0.0, 0.0, 9}};

  EXPECT_EQ(assembler.add_packet(make_packet(628, one_return), receive_time(10)), nullptr);
  EXPECT_EQ(assembler.add_packet(make_packet(629, one_return), receive_time(11)), nullptr);
  EXPECT_EQ(assembler.add_packet(make_packet(630, one_return), receive_time(12)), nullptr);
  auto cloud = assembler.add_packet(make_packet(1, one_return), receive_time(13));

  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->width, 3u);
  EXPECT_EQ(cloud->height, 1u);
  EXPECT_EQ(cloud->point_step, 16u);
  EXPECT_EQ(cloud->row_step, 48u);
  EXPECT_EQ(cloud->data.size(), 48u);
  EXPECT_TRUE(cloud->is_dense);
  EXPECT_EQ(cloud->header.frame_id, "rslidar");
  EXPECT_EQ(cloud->header.stamp.sec, 10) << "stamped with the first packet of the scan";

  ASSERT_EQ(cloud->fields.size(), 4u);
  EXPECT_EQ(cloud->fields[0].name, "x");
  EXPECT_EQ(cloud->fields[3].name, "intensity");
  EXPECT_EQ(cloud->fields[3].offset, 12u);
}

TEST(M1CloudAssemblerTest, PacketsArrivingSlightlyOutOfOrderStayInTheSameScan)
{
  M1CloudAssembler assembler{AssemblerSettings{}};
  std::vector<TestReturn> one_return{{0, 0, 5.0, 0.0, 0.0, 9}};

  EXPECT_EQ(assembler.add_packet(make_packet(301, one_return), receive_time(1)), nullptr);
  EXPECT_EQ(assembler.add_packet(make_packet(300, one_return), receive_time(1)), nullptr);
  EXPECT_EQ(assembler.add_packet(make_packet(302, one_return), receive_time(1)), nullptr);

  auto cloud = assembler.add_packet(make_packet(1, {}), receive_time(2));
  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->width, 3u);
}

TEST(M1CloudAssemblerTest, ReturnsOutsideTheDistanceLimitsAreDropped)
{
  AssemblerSettings settings;
  settings.min_distance_m = 1.0F;
  settings.max_distance_m = 50.0F;
  M1CloudAssembler assembler{settings};

  auto cloud = assemble_scan(
    assembler,
    {make_packet(
      200, {{0, 0, 0.5, 0.0, 0.0, 1}, {0, 1, 25.0, 0.0, 0.0, 2}, {0, 2, 120.0, 0.0, 0.0, 3}})});

  ASSERT_NE(cloud, nullptr);
  ASSERT_EQ(cloud->width, 1u);
  EXPECT_FLOAT_EQ(point_at(*cloud, 0).intensity, 2.0F);
}

TEST(M1CloudAssemblerTest, MalformedPacketsAreCountedAndIgnored)
{
  M1CloudAssembler assembler{AssemblerSettings{}};

  std::vector<std::uint8_t> wrong_magic = make_packet(1, {});
  wrong_magic[0] = 0x00;
  std::vector<std::uint8_t> wrong_size(100, 0);

  EXPECT_EQ(assembler.add_packet(wrong_magic, receive_time(1)), nullptr);
  EXPECT_EQ(assembler.add_packet(wrong_size, receive_time(1)), nullptr);
  EXPECT_EQ(assembler.malformed_packet_count(), 2u);
}

TEST(M1CloudAssemblerTest, LidarClockStampsTheCloudWithThePacketTimestamp)
{
  AssemblerSettings settings;
  settings.use_lidar_clock = true;
  M1CloudAssembler assembler{settings};

  std::vector<std::uint8_t> packet = make_packet(200, {{0, 0, 5.0, 0.0, 0.0, 9}});
  std::uint8_t * timestamp = packet.data() + m1_protocol::kTimestampOffset;
  timestamp[4] = 0x01;  // seconds = 0x0102 = 258
  timestamp[5] = 0x02;
  timestamp[8] = 0x03;  // microseconds = 0x03E8 = 1000
  timestamp[9] = 0xE8;

  EXPECT_EQ(assembler.add_packet(packet, receive_time(99)), nullptr);
  auto cloud = assembler.add_packet(make_packet(1, {}), receive_time(100));

  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->header.stamp.sec, 258);
  EXPECT_EQ(cloud->header.stamp.nanosec, 1'000'000u);
}

TEST(M1CloudAssemblerTest, FullScanOfReturnsFitsWithoutLosingPoints)
{
  M1CloudAssembler assembler{AssemblerSettings{}};
  std::vector<TestReturn> every_channel;
  for (std::size_t block = 0; block < m1_protocol::kBlocksPerPacket; ++block) {
    for (std::size_t channel = 0; channel < m1_protocol::kChannelsPerBlock; ++channel) {
      every_channel.push_back({block, channel, 12.0, 1.0, -2.0, 5});
    }
  }

  // Twice the single-return scan length, as in dual return mode.
  std::uint16_t packet_count = 2 * m1_protocol::kPacketsPerFrameSingleReturn;
  for (std::uint16_t sequence_number = 1; sequence_number <= packet_count; ++sequence_number) {
    EXPECT_EQ(
      assembler.add_packet(make_packet(sequence_number, every_channel), receive_time(1)), nullptr);
  }
  auto cloud = assembler.add_packet(make_packet(1, {}), receive_time(2));

  ASSERT_NE(cloud, nullptr);
  EXPECT_EQ(cloud->width, packet_count * m1_protocol::kPointsPerPacket);
  EXPECT_EQ(cloud->data.size(), cloud->width * cloud->point_step);
}

}  // namespace
}  // namespace cortex_rslidar::rslidar_driver
