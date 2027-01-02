#include "cortex_perception/sensor_fusion/ground_remove.hpp"

#include <vector>

namespace cortex_perception::sensor_fusion
{
//range filter function - finds max value for range and filters out points above max range
std::vector<Point> remove_ground(const std::vector<Point> & points, double min_ground_z)
{
  std::vector<Point> non_ground_points;
  non_ground_points.reserve(points.size());

  for (const Point & p : points) {
    if (p.z >= min_ground_z) {
      non_ground_points.push_back(p);
    }
  }

  return non_ground_points;
}

}  // namespace cortex_perception::sensor_fusion