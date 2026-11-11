#include "cortex_interfaces/msg/cone_array.hpp"
#include "cortex_planning/local_path/internal/local_path_node.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/path.hpp"

namespace cortex_planning::local_path
{
namespace
{
using cortex_utils::testing::TestContainer;

class LocalPathNodeTest : public cortex_utils::testing::RosTest
{
protected:
  TestContainer container_;
  internal::LocalPathNode<TestContainer> node_{container_, rclcpp::NodeOptions()};
};

TEST_F(LocalPathNodeTest, PublishesOnePathPerLocalMapInTheSameFrame)
{
  cortex_interfaces::msg::ConeArray local_map;
  local_map.header.stamp.sec = 9;
  local_map.header.frame_id = cortex_utils::frames::kBaseLink;
  container_
    .subscription<cortex_interfaces::msg::ConeArray>(cortex_utils::topics::kSlamMapLocal)
    ->deliver(local_map);

  const auto local_path_publisher =
    container_.publisher<nav_msgs::msg::Path>(cortex_utils::topics::kPathLocal);
  ASSERT_EQ(local_path_publisher->message_count(), 1u);
  EXPECT_EQ(local_path_publisher->last_message()->header, local_map.header);
}

}  // namespace
}  // namespace cortex_planning::local_path
