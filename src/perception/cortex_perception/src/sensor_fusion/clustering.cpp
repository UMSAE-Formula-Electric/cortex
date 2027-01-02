#include "cortex_perception/sensor_fusion/clustering.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <cmath>
#include <memory>
#include <vector>

namespace cortex_perception::sensor_fusion
{
//range filter function - finds max value for range and filters out poins above max range
std::vector<Point> filter_by_range(const std::vector<Point> & points, double max_range_m)
{
  std::vector<Point> in_range;
  in_range.reserve(points.size());

  for (const Point & point : points) {
    if (std::hypot(point.x, point.y) <= max_range_m) {
      in_range.push_back(point);
    }
  }
  return in_range;
}

//cluster_points - clusters points via euclidean clustering and returns the resulting clusters
std::vector<Cluster> cluster_points(
  const std::vector<Point> & points, double tolerance_m, int min_size, int max_size)
{
  if (points.empty()) {
    return {};
  }

  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  cloud->reserve(points.size());
  //add to pcl points
  for (const Point & point : points) {
    pcl::PointXYZI pcl_point;
    pcl_point.x = point.x;
    pcl_point.y = point.y;
    pcl_point.z = point.z;
    pcl_point.intensity = point.intensity;
    cloud->push_back(pcl_point);
  }

  //store cloud in kdtree
  auto tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZI>>();
  tree->setInputCloud(cloud);

  //define parameters, search method, and input cloud for extraction
  pcl::EuclideanClusterExtraction<pcl::PointXYZI> extraction;
  extraction.setClusterTolerance(tolerance_m);
  extraction.setMinClusterSize(min_size);
  extraction.setMaxClusterSize(max_size);
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(cloud);

  std::vector<pcl::PointIndices> cluster_indices;
  extraction.extract(cluster_indices);

  std::vector<Cluster> clusters;
  clusters.reserve(cluster_indices.size());
  for (const auto & indices : cluster_indices) {
    Cluster cluster;
    cluster.reserve(indices.indices.size());
    for (const auto kIndex : indices.indices) {
      cluster.push_back(points[kIndex]);
    }
    clusters.push_back(cluster);
  }
  return clusters;
}
}  // namespace cortex_perception::sensor_fusion