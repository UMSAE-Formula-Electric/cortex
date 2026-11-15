#include "cortex_rslidar/rslidar_driver/m1_cloud_assembler.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <numbers>
#include <utility>

#include "cortex_rslidar/rslidar_driver/m1_protocol.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace cortex_rslidar::rslidar_driver
{
namespace
{
struct PointXyzi
{
  float x;
  float y;
  float z;
  float intensity;
};
static_assert(sizeof(PointXyzi) == 16);

/// A packet whose sequence number is this far below the highest one seen starts a new scan.
/// Smaller drops are packets that arrived out of order and still belong to the current scan.
constexpr std::uint16_t kReorderTolerance = 10;

/// Angles on the wire are whole hundredths of a degree, so sine and cosine are looked up
/// instead of computed. The table spans -90 to +90 degrees, well beyond the sensor's field of
/// view (120 by 25 degrees).
class AngleTable
{
public:
  static constexpr int kMaxAngle = 90 * m1_protocol::kAngleUnitsPerDegree;

  AngleTable()
  {
    for (int angle = -kMaxAngle; angle <= kMaxAngle; ++angle) {
      double radians =
        static_cast<double>(angle) / m1_protocol::kAngleUnitsPerDegree * std::numbers::pi / 180.0;
      sines_[index_of(angle)] = static_cast<float>(std::sin(radians));
      cosines_[index_of(angle)] = static_cast<float>(std::cos(radians));
    }
  }

  static bool contains(int angle)
  {
    return angle >= -kMaxAngle && angle <= kMaxAngle;
  }

  float sine(int angle) const
  {
    return sines_[index_of(angle)];
  }

  float cosine(int angle) const
  {
    return cosines_[index_of(angle)];
  }

private:
  /// @return Table position of an angle. Only valid for angles accepted by contains().
  static std::size_t index_of(int angle)
  {
    return static_cast<std::size_t>(static_cast<std::ptrdiff_t>(angle) + kMaxAngle);
  }

  std::array<float, 2 * kMaxAngle + 1> sines_{};
  std::array<float, 2 * kMaxAngle + 1> cosines_{};
};

const AngleTable & angle_table()
{
  static const AngleTable kTable;
  return kTable;
}

bool has_valid_layout(std::span<const std::uint8_t> packet)
{
  return packet.size() == m1_protocol::kPacketSize &&
         std::equal(
           m1_protocol::kPacketMagic.begin(), m1_protocol::kPacketMagic.end(), packet.begin());
}

std::uint64_t read_big_endian(const std::uint8_t * bytes, std::size_t size)
{
  std::uint64_t value = 0;
  for (std::size_t index = 0; index < size; ++index) {
    value = (value << 8U) | bytes[index];
  }
  return value;
}

builtin_interfaces::msg::Time lidar_clock_time(std::span<const std::uint8_t> packet)
{
  const std::uint8_t * timestamp = packet.data() + m1_protocol::kTimestampOffset;
  builtin_interfaces::msg::Time time;
  time.sec =
    static_cast<std::int32_t>(read_big_endian(timestamp, m1_protocol::kTimestampSecondsSize));
  time.nanosec = static_cast<std::uint32_t>(
    1000U *
    read_big_endian(
      timestamp + m1_protocol::kTimestampSecondsSize, m1_protocol::kTimestampMicrosecondsSize));
  return time;
}

sensor_msgs::msg::PointField make_float_field(const char * name, std::uint32_t offset)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1;
  return field;
}
}  // namespace

M1CloudAssembler::M1CloudAssembler(AssemblerSettings settings) : settings_{std::move(settings)} {}

std::unique_ptr<sensor_msgs::msg::PointCloud2> M1CloudAssembler::add_packet(
  std::span<const std::uint8_t> packet, const builtin_interfaces::msg::Time & receive_time)
{
  if (!has_valid_layout(packet)) {
    ++malformed_packet_count_;
    return nullptr;
  }

  std::uint16_t sequence_number =
    m1_protocol::read_uint16(packet.data() + m1_protocol::kSequenceNumberOffset);

  std::unique_ptr<sensor_msgs::msg::PointCloud2> finished_cloud;
  bool starts_new_scan = !cloud_ || sequence_number + kReorderTolerance < highest_sequence_number_;
  if (starts_new_scan) {
    if (cloud_) {
      finished_cloud = finish_cloud();
    }
    start_cloud(packet, receive_time);
    highest_sequence_number_ = sequence_number;
  } else {
    highest_sequence_number_ = std::max(highest_sequence_number_, sequence_number);
  }

  decode_points(packet);
  return finished_cloud;
}

void M1CloudAssembler::start_cloud(
  std::span<const std::uint8_t> first_packet, const builtin_interfaces::msg::Time & receive_time)
{
  cloud_ = std::make_unique<sensor_msgs::msg::PointCloud2>();
  cloud_->header.frame_id = settings_.frame_id;
  cloud_->header.stamp = settings_.use_lidar_clock ? lidar_clock_time(first_packet) : receive_time;
  cloud_->data.resize(
    m1_protocol::kPacketsPerFrameSingleReturn * m1_protocol::kPointsPerPacket * sizeof(PointXyzi));
  point_count_ = 0;
}

std::unique_ptr<sensor_msgs::msg::PointCloud2> M1CloudAssembler::finish_cloud()
{
  cloud_->data.resize(point_count_ * sizeof(PointXyzi));
  cloud_->fields = {
    make_float_field("x", offsetof(PointXyzi, x)), make_float_field("y", offsetof(PointXyzi, y)),
    make_float_field("z", offsetof(PointXyzi, z)),
    make_float_field("intensity", offsetof(PointXyzi, intensity))};
  cloud_->height = 1;
  cloud_->width = static_cast<std::uint32_t>(point_count_);
  cloud_->point_step = sizeof(PointXyzi);
  cloud_->row_step = cloud_->width * cloud_->point_step;
  cloud_->is_bigendian = false;
  cloud_->is_dense = true;
  return std::move(cloud_);
}

void M1CloudAssembler::decode_points(std::span<const std::uint8_t> packet)
{
  // Dual return mode doubles the packets per scan, so the buffer grows when a scan outruns it.
  std::size_t bytes_needed = (point_count_ + m1_protocol::kPointsPerPacket) * sizeof(PointXyzi);
  if (bytes_needed > cloud_->data.size()) {
    cloud_->data.resize(std::max(bytes_needed, 2 * cloud_->data.size()));
  }

  const AngleTable & angles = angle_table();
  std::uint8_t * write_position = cloud_->data.data() + point_count_ * sizeof(PointXyzi);

  for (std::size_t block = 0; block < m1_protocol::kBlocksPerPacket; ++block) {
    for (std::size_t channel = 0; channel < m1_protocol::kChannelsPerBlock; ++channel) {
      const std::uint8_t * bytes = packet.data() + m1_protocol::channel_offset(block, channel);

      float distance =
        static_cast<float>(m1_protocol::read_uint16(bytes + m1_protocol::kChannelDistanceOffset)) *
        m1_protocol::kDistanceResolutionM;
      if (distance < settings_.min_distance_m || distance > settings_.max_distance_m) {
        continue;
      }

      int pitch = m1_protocol::read_uint16(bytes + m1_protocol::kChannelPitchOffset) -
                  m1_protocol::kAngleOffset;
      int yaw = m1_protocol::read_uint16(bytes + m1_protocol::kChannelYawOffset) -
                m1_protocol::kAngleOffset;
      if (!AngleTable::contains(pitch) || !AngleTable::contains(yaw)) {
        continue;
      }

      float horizontal_distance = distance * angles.cosine(pitch);
      PointXyzi point{
        horizontal_distance * angles.cosine(yaw), horizontal_distance * angles.sine(yaw),
        distance * angles.sine(pitch),
        static_cast<float>(bytes[m1_protocol::kChannelIntensityOffset])};
      std::memcpy(write_position, &point, sizeof(PointXyzi));
      write_position += sizeof(PointXyzi);
      ++point_count_;
    }
  }
}

}  // namespace cortex_rslidar::rslidar_driver
