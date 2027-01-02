#include "cortex_perception/sensor_fusion/ground_remove.hpp"
#include "gtest/gtest.h"

#include <vector>

namespace cortex_perception::sensor_fusion
{
namespace
{

TEST(GroundRemovalTest, DropsPointsBelowThreshold)
{
  using cortex_perception::sensor_fusion::internal::Point;
  using cortex_perception::sensor_fusion::internal::remove_ground;

  const std::vector<Point> points = {
    {1.0F, 0.0F, -0.8F, 10.0F},  // below -0.5 -> should be dropped
    {2.0F, 0.0F, -0.5F, 10.0F},  // exactly -0.5 -> should be kept
    {3.0F, 0.0F, -0.1F, 10.0F},  // above -0.5 -> should be kept
    {4.0F, 0.0F, 0.2F, 10.0F},   // above -0.5 -> should be kept
  };

  const auto filtered = remove_ground(points, -0.5);

  ASSERT_EQ(filtered.size(), 3U);
  EXPECT_FLOAT_EQ(filtered[0].z, -0.5F);
  EXPECT_FLOAT_EQ(filtered[1].z, -0.1F);
  EXPECT_FLOAT_EQ(filtered[2].z, 0.2F);
}

TEST(GroundRemovalTest, ReturnsEmptyVectorForEmptyInput)
{
  using cortex_perception::sensor_fusion::Point;
  using cortex_perception::sensor_fusion::remove_ground;

  const std::vector<Point> empty_points;
  const auto filtered = remove_ground(empty_points, -0.5);

  EXPECT_TRUE(filtered.empty());
}

}  // namespace
}  // namespace cortex_perception::sensor_fusion

