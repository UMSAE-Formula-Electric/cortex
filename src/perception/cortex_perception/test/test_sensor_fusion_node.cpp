#include "cortex_interfaces/msg/cone_array.hpp"
#include "cortex_perception/sensor_fusion/internal/sensor_fusion_node.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace cortex_perception::sensor_fusion
{
namespace
{
using cortex_interfaces::msg::ConeArray;
using cortex_utils::testing::TestContainer;

class SensorFusionNodeTest : public cortex_utils::testing::RosTest
{
protected:
  TestContainer container_;
  internal::SensorFusionNode<TestContainer> node_{container_, rclcpp::NodeOptions()};
};

TEST_F(SensorFusionNodeTest, PublishesOneConeArrayPerPointCloud)
{
  sensor_msgs::msg::PointCloud2 point_cloud;
  point_cloud.header.stamp.sec = 12;
  point_cloud.header.stamp.nanosec = 500;
  point_cloud.header.frame_id = "rslidar";

  container_.subscription<sensor_msgs::msg::PointCloud2>(cortex_utils::topics::kLidarPoints)
    ->deliver(point_cloud);

  const auto cones_publisher =
    container_.publisher<ConeArray>(cortex_utils::topics::kPerceptionCones);
  ASSERT_EQ(cones_publisher->message_count(), 1u);
  EXPECT_EQ(cones_publisher->last_message()->header.stamp, point_cloud.header.stamp);
  EXPECT_EQ(cones_publisher->last_message()->header.frame_id, cortex_utils::frames::kBaseLink);
}

TEST_F(SensorFusionNodeTest, ImagesAloneDoNotTriggerOutput)
{
  container_.subscription<sensor_msgs::msg::Image>(cortex_utils::topics::kCameraImage)
    ->deliver(sensor_msgs::msg::Image{});

  EXPECT_EQ(
    container_.publisher<ConeArray>(cortex_utils::topics::kPerceptionCones)->message_count(), 0u);
}

}  // namespace
}  // namespace cortex_perception::sensor_fusion
