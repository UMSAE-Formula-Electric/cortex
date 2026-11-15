#ifndef M1_TEST_PACKET_HPP
#define M1_TEST_PACKET_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "cortex_rslidar/rslidar_driver/m1_protocol.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace cortex_rslidar::rslidar_driver::testing
{
/// One laser return to place in a synthetic packet.
struct TestReturn
{
  std::size_t block;
  std::size_t channel;
  double distance_m;
  double pitch_degrees;
  double yaw_degrees;
  std::uint8_t intensity;
};

/// Builds a well-formed MSOP packet. Channels that are not listed carry "no return".
inline std::vector<std::uint8_t> make_packet(
  std::uint16_t sequence_number, const std::vector<TestReturn> & returns)
{
  std::vector<std::uint8_t> packet(m1_protocol::kPacketSize, 0);
  std::copy(m1_protocol::kPacketMagic.begin(), m1_protocol::kPacketMagic.end(), packet.begin());
  m1_protocol::write_uint16(packet.data() + m1_protocol::kSequenceNumberOffset, sequence_number);

  auto to_wire_angle = [](double degrees) {
    return static_cast<std::uint16_t>(
      std::lround(degrees * m1_protocol::kAngleUnitsPerDegree) + m1_protocol::kAngleOffset);
  };

  for (const TestReturn & test_return : returns) {
    std::uint8_t * bytes =
      packet.data() + m1_protocol::channel_offset(test_return.block, test_return.channel);
    m1_protocol::write_uint16(
      bytes + m1_protocol::kChannelDistanceOffset,
      static_cast<std::uint16_t>(
        std::lround(test_return.distance_m / m1_protocol::kDistanceResolutionM)));
    m1_protocol::write_uint16(
      bytes + m1_protocol::kChannelPitchOffset, to_wire_angle(test_return.pitch_degrees));
    m1_protocol::write_uint16(
      bytes + m1_protocol::kChannelYawOffset, to_wire_angle(test_return.yaw_degrees));
    bytes[m1_protocol::kChannelIntensityOffset] = test_return.intensity;
  }
  return packet;
}

struct TestPoint
{
  float x;
  float y;
  float z;
  float intensity;
};

inline TestPoint point_at(const sensor_msgs::msg::PointCloud2 & cloud, std::size_t index)
{
  TestPoint point{};
  std::memcpy(&point, cloud.data.data() + index * cloud.point_step, sizeof(TestPoint));
  return point;
}

}  // namespace cortex_rslidar::rslidar_driver::testing

#endif  // M1_TEST_PACKET_HPP
