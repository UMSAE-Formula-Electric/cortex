#ifndef CORTEX_RSLIDAR_RSLIDAR_DRIVER_M1_CLOUD_ASSEMBLER_HPP
#define CORTEX_RSLIDAR_RSLIDAR_DRIVER_M1_CLOUD_ASSEMBLER_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace cortex_rslidar::rslidar_driver
{
struct AssemblerSettings
{
  std::string frame_id{"rslidar"};
  float min_distance_m{0.2F};
  float max_distance_m{200.0F};
  /// Stamp clouds with the sensor's own clock. Only meaningful when the sensor is time-synced.
  bool use_lidar_clock{false};
};

/**
 * @brief Turns the stream of M1 MSOP packets into one point cloud per scan.
 *
 * Points are decoded straight into the data buffer of the PointCloud2 message that will be
 * published, so a point is written exactly once between the network and the subscriber.
 *
 * Cloud layout: unorganized (height 1), dense (returns outside the distance limits are dropped),
 * 16 bytes per point with float32 fields x, y, z, intensity. Axes follow the sensor: x forward
 * out of the window, y left, z up.
 */
class M1CloudAssembler
{
public:
  explicit M1CloudAssembler(AssemblerSettings settings);

  /**
   * @brief Decodes one packet into the scan being assembled.
   *
   * @param packet        Payload of one UDP datagram from the MSOP port.
   * @param receive_time  Host time at which the packet arrived.
   * @return The finished cloud of the previous scan when this packet is the first of a new scan,
   *         otherwise nullptr. Malformed packets are counted and ignored.
   */
  std::unique_ptr<sensor_msgs::msg::PointCloud2> add_packet(
    std::span<const std::uint8_t> packet, const builtin_interfaces::msg::Time & receive_time);

  std::uint64_t malformed_packet_count() const
  {
    return malformed_packet_count_;
  }

private:
  void start_cloud(
    std::span<const std::uint8_t> first_packet, const builtin_interfaces::msg::Time & receive_time);
  std::unique_ptr<sensor_msgs::msg::PointCloud2> finish_cloud();
  void decode_points(std::span<const std::uint8_t> packet);

  AssemblerSettings settings_;
  std::unique_ptr<sensor_msgs::msg::PointCloud2> cloud_;
  std::size_t point_count_{0};
  std::uint16_t highest_sequence_number_{0};
  std::uint64_t malformed_packet_count_{0};
};

}  // namespace cortex_rslidar::rslidar_driver

#endif  // CORTEX_RSLIDAR_RSLIDAR_DRIVER_M1_CLOUD_ASSEMBLER_HPP
