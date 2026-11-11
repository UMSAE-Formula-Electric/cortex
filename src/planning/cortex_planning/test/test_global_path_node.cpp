#include "cortex_planning/global_path/internal/global_path_node.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"

namespace cortex_planning::global_path
{
namespace
{
using cortex_utils::testing::TestContainer;

class GlobalPathNodeTest : public cortex_utils::testing::RosTest
{
protected:
  TestContainer container_;
  internal::GlobalPathNode<TestContainer> node_{container_, rclcpp::NodeOptions()};
};

TEST_F(GlobalPathNodeTest, PublishesPathAndFinishedFlagPerPoseGuess)
{
  nav_msgs::msg::Odometry pose_guess;
  pose_guess.header.stamp.sec = 21;
  container_.subscription<nav_msgs::msg::Odometry>(cortex_utils::topics::kSlamPoseGuess)
    ->deliver(pose_guess);

  const auto global_path =
    container_.publisher<nav_msgs::msg::Path>(cortex_utils::topics::kPathGlobal)->last_message();
  ASSERT_NE(global_path, nullptr);
  EXPECT_EQ(global_path->header.frame_id, cortex_utils::frames::kMap);
  EXPECT_EQ(global_path->header.stamp.sec, 21);

  const auto path_finished =
    container_.publisher<std_msgs::msg::Bool>(cortex_utils::topics::kPathFinished)->last_message();
  ASSERT_NE(path_finished, nullptr);
  EXPECT_FALSE(path_finished->data);
}

}  // namespace
}  // namespace cortex_planning::global_path
