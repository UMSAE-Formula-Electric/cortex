#include "cortex_interfaces/msg/cone.hpp"
#include "cortex_interfaces/msg/cone_array.hpp"
#include "cortex_mapping/slam/internal/slam_node.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/odometry.hpp"

namespace cortex_mapping::slam
{
namespace
{
using cortex_interfaces::msg::Cone;
using cortex_interfaces::msg::ConeArray;
using cortex_utils::testing::TestContainer;

Cone make_cone(double x, double y)
{
  Cone cone;
  cone.position.x = x;
  cone.position.y = y;
  cone.color = Cone::COLOR_BLUE;
  return cone;
}

class SlamNodeTest : public cortex_utils::testing::RosTest
{
protected:
  TestContainer container_;
  internal::SlamNode<TestContainer> node_{
    container_, rclcpp::NodeOptions().parameter_overrides({{"local_map_range_m", 10.0}})};
};

TEST_F(SlamNodeTest, PublishesStateAndBothMapsPerConeObservation)
{
  ConeArray observed_cones;
  observed_cones.header.stamp.sec = 3;
  observed_cones.header.frame_id = cortex_utils::frames::kBaseLink;
  observed_cones.cones = {make_cone(5.0, 1.5), make_cone(40.0, -1.5)};

  container_.subscription<ConeArray>(cortex_utils::topics::kPerceptionCones)
    ->deliver(observed_cones);

  const auto state =
    container_.publisher<nav_msgs::msg::Odometry>(cortex_utils::topics::kSlamState)->last_message();
  ASSERT_NE(state, nullptr);
  EXPECT_EQ(state->header.frame_id, cortex_utils::frames::kMap);
  EXPECT_EQ(state->child_frame_id, cortex_utils::frames::kBaseLink);
  EXPECT_EQ(state->header.stamp.sec, 3);

  const auto global_map =
    container_.publisher<ConeArray>(cortex_utils::topics::kSlamMapGlobal)->last_message();
  ASSERT_NE(global_map, nullptr);
  EXPECT_EQ(global_map->header.frame_id, cortex_utils::frames::kMap);

  const auto local_map =
    container_.publisher<ConeArray>(cortex_utils::topics::kSlamMapLocal)->last_message();
  ASSERT_NE(local_map, nullptr);
  EXPECT_EQ(local_map->header.frame_id, cortex_utils::frames::kBaseLink);
  ASSERT_EQ(local_map->cones.size(), 1u) << "the cone 40 m away is outside local_map_range_m";
  EXPECT_DOUBLE_EQ(local_map->cones.front().position.x, 5.0);
}

}  // namespace
}  // namespace cortex_mapping::slam
