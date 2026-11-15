#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <thread>
#include <vector>

#include "cortex_rslidar/rslidar_driver/internal/rslidar_driver_node.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "m1_test_packet.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace cortex_rslidar::rslidar_driver
{
namespace
{
using cortex_utils::testing::TestContainer;

constexpr std::uint16_t kTestPort = 46699;

/// Plays the role of the sensor: sends datagrams to the driver over the loopback interface.
class LoopbackSender
{
public:
  LoopbackSender() : socket_{::socket(AF_INET, SOCK_DGRAM, 0)}
  {
    destination_.sin_family = AF_INET;
    destination_.sin_port = htons(kTestPort);
    destination_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  }

  ~LoopbackSender()
  {
    ::close(socket_);
  }

  void send(const std::vector<std::uint8_t> & packet) const
  {
    ::sendto(
      socket_, packet.data(), packet.size(), 0,
      reinterpret_cast<const sockaddr *>(&destination_),  // NOLINT: required by the sockets API
      sizeof(destination_));
  }

private:
  int socket_;
  sockaddr_in destination_{};
};

class RslidarDriverNodeTest : public cortex_utils::testing::RosTest
{
};

TEST_F(RslidarDriverNodeTest, PacketsOnTheMsopPortBecomePointClouds)
{
  TestContainer container;
  internal::RslidarDriverNode<TestContainer> node{
    container, rclcpp::NodeOptions().parameter_overrides(
                 {{"msop_port", static_cast<int>(kTestPort)}, {"frame_id", "test_lidar"}})};
  auto point_cloud_publisher =
    container.publisher<sensor_msgs::msg::PointCloud2>(cortex_utils::topics::kLidarPoints);

  // Two returns per packet. The scan boundary is the drop from sequence number 100 back to 1.
  std::vector<testing::TestReturn> returns{{0, 0, 10.0, 0.0, 0.0, 50}, {1, 0, 10.0, 0.0, 0.0, 50}};
  LoopbackSender sender;
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
  while (point_cloud_publisher->message_count() == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    sender.send(testing::make_packet(100, returns));
    sender.send(testing::make_packet(1, returns));
    std::this_thread::sleep_for(std::chrono::milliseconds{20});
  }

  ASSERT_GT(point_cloud_publisher->message_count(), 0u) << "no point cloud within 5 s";
  auto cloud = point_cloud_publisher->messages().front();
  EXPECT_EQ(cloud->header.frame_id, "test_lidar");
  EXPECT_EQ(cloud->point_step, 16u);
  ASSERT_GT(cloud->width, 0u);
  EXPECT_EQ(cloud->width % 2, 0u);
  EXPECT_NEAR(testing::point_at(*cloud, 0).x, 10.0F, 1e-4F);
  EXPECT_FLOAT_EQ(testing::point_at(*cloud, 0).intensity, 50.0F);
}

}  // namespace
}  // namespace cortex_rslidar::rslidar_driver
