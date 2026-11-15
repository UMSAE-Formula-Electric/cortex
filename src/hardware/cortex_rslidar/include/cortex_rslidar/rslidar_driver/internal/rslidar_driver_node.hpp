#ifndef CORTEX_RSLIDAR_RSLIDAR_DRIVER_INTERNAL_RSLIDAR_DRIVER_NODE_HPP
#define CORTEX_RSLIDAR_RSLIDAR_DRIVER_INTERNAL_RSLIDAR_DRIVER_NODE_HPP

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <span>
#include <stop_token>
#include <system_error>
#include <thread>
#include <utility>

#include "cortex_rslidar/rslidar_driver/m1_cloud_assembler.hpp"
#include "cortex_rslidar/rslidar_driver/parameters.hpp"
#include "cortex_rslidar/rslidar_driver/udp_receiver.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/stoppable_sleep.hpp"
#include "cortex_utils/topics.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace cortex_rslidar::rslidar_driver::internal
{
/**
 * @brief Implementation of the rslidar_driver node ("rslidar_sdk" on the diagram).
 *
 * Reads        UDP packets from a RoboSense M1 or M1 Plus on msop_port
 * Publishes    /rslidar_points    sensor_msgs/PointCloud2    one message per scan (10 Hz)
 *
 * The node has no subscriptions or timers. A dedicated thread blocks on the socket, decodes
 * each packet into the cloud being assembled and publishes the cloud when the scan is complete.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class RslidarDriverNode
{
public:
  RslidarDriverNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("rslidar_driver", options)},
    parameters_{*node_},
    point_cloud_publisher_{container.template create_publisher<sensor_msgs::msg::PointCloud2>(
      *node_, cortex_utils::topics::kLidarPoints, cortex_utils::qos::sensor_data())},
    receive_thread_{[this](const std::stop_token & stop_token) { receive_loop(stop_token); }}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  static constexpr std::chrono::milliseconds kReceiveTimeout{500};
  static constexpr std::chrono::milliseconds kRetryInterval{1000};
  static constexpr int kWarningIntervalMs = 5000;
  /// Larger than any Ethernet payload, so an oversized datagram is detected instead of truncated
  /// to a valid-looking length.
  static constexpr std::size_t kReceiveBufferSize = 2048;

  void receive_loop(const std::stop_token & stop_token)
  {
    while (!stop_token.stop_requested() && rclcpp::ok()) {
      try {
        UdpReceiver receiver{static_cast<std::uint16_t>(parameters_.msop_port)};
        RCLCPP_INFO(
          node_->get_logger(), "Listening for RoboSense M1 packets on UDP port %d.",
          parameters_.msop_port);
        publish_scans(receiver, stop_token);
      } catch (const std::system_error & error) {
        RCLCPP_ERROR(node_->get_logger(), "LiDAR socket failed, retrying in 1 s: %s", error.what());
        cortex_utils::stoppable_sleep(stop_token, kRetryInterval);
      }
    }
  }

  void publish_scans(UdpReceiver & receiver, const std::stop_token & stop_token)
  {
    M1CloudAssembler assembler{AssemblerSettings{
      parameters_.frame_id, static_cast<float>(parameters_.min_distance_m),
      static_cast<float>(parameters_.max_distance_m), parameters_.use_lidar_clock}};
    std::array<std::uint8_t, kReceiveBufferSize> buffer{};

    while (!stop_token.stop_requested() && rclcpp::ok()) {
      std::size_t packet_size = receiver.receive(buffer, kReceiveTimeout);
      if (packet_size == 0) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), kWarningIntervalMs,
          "No LiDAR packets on UDP port %d. Check the cable, the sensor's destination IP and "
          "port, and the host firewall.",
          parameters_.msop_port);
        continue;
      }

      auto point_cloud = assembler.add_packet(
        std::span<const std::uint8_t>{buffer.data(), packet_size}, node_->now());
      if (point_cloud) {
        point_cloud_publisher_->publish(std::move(point_cloud));
      }
    }
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::PublisherOf<ContainerT, sensor_msgs::msg::PointCloud2> point_cloud_publisher_;

  // Declared last: it is the first member destroyed, which stops and joins the thread while
  // everything the thread uses is still alive.
  std::jthread receive_thread_;
};

}  // namespace cortex_rslidar::rslidar_driver::internal

#endif  // CORTEX_RSLIDAR_RSLIDAR_DRIVER_INTERNAL_RSLIDAR_DRIVER_NODE_HPP
