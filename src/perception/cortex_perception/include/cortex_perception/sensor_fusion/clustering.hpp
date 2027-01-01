#ifndef CORTEX_PERCEPTION_SENSOR_FUSION_CLUSTERING_HPP
#define CORTEX_PERCEPTION_SENSOR_FUSION_CLUSTERING_HPP

#include <vector>

namespace cortex_perception::sensor_fusion
{
struct Point
{
  float x;
  float y;
  float z;
  float intensity;
};

using Cluster = std::vector<Point>;

///keeps the points within max_range_m of the LiDAR, measured in the x-y plane.
std::vector<Point> filter_by_range(const std::vector<Point> & points, double max_range_m);

///groups neighbouring points, groups outside the size limits are dropped.
std::vector<Cluster> cluster_points(
  const std::vector<Point> & points, double tolerance_m, int min_size, int max_size);
}  // namespace cortex_perception::sensor_fusion

#endif  // CORTEX_PERCEPTION_SENSOR_FUSION_CLUSTERING_HPP