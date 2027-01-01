#include <vector>

#include "cortex_perception/sensor_fusion/clustering.hpp"
#include "gtest/gtest.h"

namespace cortex_perception::sensor_fusion
{
namespace
{
TEST(FilterByRange, KeepsOnlyPointsWithinRange)
{
  const std::vector<Point> points{{3.0F, 4.0F, 0.0F, 1.0F}, {30.0F, 0.0F, 0.0F, 2.0F}};

  const auto in_range = filter_by_range(points, 25.0);

  ASSERT_EQ(in_range.size(), 1u);
  EXPECT_FLOAT_EQ(in_range[0].intensity, 1.0F);
}

TEST(ClusterPoints, EmptyInputGivesNoClusters)
{
  EXPECT_TRUE(cluster_points({}, 0.3, 3, 100).empty());
}

TEST(ClusterPoints, SeparatesTwoDistantGroups)
{
  const std::vector<Point> points{{1.0F, 0.0F, 0.0F, 1.0F}, {1.1F, 0.0F, 0.0F, 1.0F},
                                  {1.2F, 0.0F, 0.0F, 1.0F}, {5.0F, 0.0F, 0.0F, 1.0F},
                                  {5.1F, 0.0F, 0.0F, 1.0F}, {5.2F, 0.0F, 0.0F, 1.0F}};

  const auto clusters = cluster_points(points, 0.3, 3, 100);

  ASSERT_EQ(clusters.size(), 2u);
  EXPECT_EQ(clusters[0].size(), 3u);
  EXPECT_EQ(clusters[1].size(), 3u);
}

TEST(ClusterPoints, DropsGroupSmallerThanMinimum)
{
  const std::vector<Point> points{{1.0F, 0.0F, 0.0F, 1.0F}, {1.1F, 0.0F, 0.0F, 1.0F}};

  EXPECT_TRUE(cluster_points(points, 0.3, 3, 100).empty());
}

TEST(ClusterPoints, DropsGroupLargerThanMaximum)
{
  const std::vector<Point> points{
    {1.0F, 0.0F, 0.0F, 1.0F}, {1.1F, 0.0F, 0.0F, 1.0F}, {1.2F, 0.0F, 0.0F, 1.0F}};

  EXPECT_TRUE(cluster_points(points, 0.3, 1, 2).empty());
}
}  // namespace
}  // namespace cortex_perception::sensor_fusion