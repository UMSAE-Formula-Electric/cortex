#ifndef CORTEX_PERCEPTION_SENSOR_FUSION_GROUND_REMOVE_HPP
#define CORTEX_PERCEPTION_SENSOR_FUSION_GROUND_REMOVE_HPP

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

std::vector<Point> remove_ground(const std::vector<Point> & points, double min_ground_z);
}  // namespace cortex_perception::sensor_fusion

#endif  // CORTEX_PERCEPTION_SENSOR_FUSION_CLUSTERING_HPP