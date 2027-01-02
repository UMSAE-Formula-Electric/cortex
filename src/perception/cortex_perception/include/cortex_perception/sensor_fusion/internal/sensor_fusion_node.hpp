#ifndef CORTEX_PERCEPTION_SENSOR_FUSION_INTERNAL_SENSOR_FUSION_NODE_HPP
#define CORTEX_PERCEPTION_SENSOR_FUSION_INTERNAL_SENSOR_FUSION_NODE_HPP

#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include "cortex_interfaces/msg/cone.hpp"
#include "cortex_interfaces/msg/cone_array.hpp"
#include "cortex_perception/sensor_fusion/clustering.hpp"
#include "cortex_perception/sensor_fusion/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
namespace cortex_perception::sensor_fusion::internal
{
/**
 * @brief Implementation of the sensor_fusion node.
 *
 * Subscribes   /color/image_raw     sensor_msgs/Image          from the LUCID camera driver
 *              /rslidar_points      sensor_msgs/PointCloud2    from the RoboSense LiDAR driver
 * Publishes    /perception/cones    cortex_interfaces/ConeArray
 *
 * The LiDAR sets the pace: one ConeArray is published per point cloud, fused with the newest
 * camera image when that image is recent enough.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */

inline std::vector<Point> read_points(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (cloud.data.empty()) {
    return {};
  }

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");
  sensor_msgs::PointCloud2ConstIterator<float> iter_intensity(cloud, "intensity");

  std::vector<Point> points;
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);

  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++iter_intensity) {
    const float kX = *iter_x;
    const float kY = *iter_y;
    const float kZ = *iter_z;
    const float kIntensity = *iter_intensity;

    if (
      !std::isfinite(kX) || !std::isfinite(kY) || !std::isfinite(kZ) ||
      !std::isfinite(kIntensity)) {
      continue;
    }
    points.push_back({kX, kY, kZ, kIntensity});
  }
  return points;
}

template <class ContainerT>
class SensorFusionNode
{
public:
  SensorFusionNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("sensor_fusion", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    cones_publisher_{container.template create_publisher<cortex_interfaces::msg::ConeArray>(
      *node_, cortex_utils::topics::kPerceptionCones, cortex_utils::qos::latest())},
    image_subscription_{container.template create_subscription<sensor_msgs::msg::Image>(
      *node_, cortex_utils::topics::kCameraImage, cortex_utils::qos::sensor_data(),
      [this](std::shared_ptr<const sensor_msgs::msg::Image> image) {
        latest_image_ = std::move(image);
      })},
    point_cloud_subscription_{container.template create_subscription<sensor_msgs::msg::PointCloud2>(
      *node_, cortex_utils::topics::kLidarPoints, cortex_utils::qos::sensor_data(),
      [this](const std::shared_ptr<const sensor_msgs::msg::PointCloud2> & point_cloud) {
        on_point_cloud(*point_cloud);
      })}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_point_cloud(const sensor_msgs::msg::PointCloud2 & point_cloud)
  {
    auto cones = std::make_unique<cortex_interfaces::msg::ConeArray>();
    cones->header.stamp = point_cloud.header.stamp;
    cones->header.frame_id = cortex_utils::frames::kBaseLink;
    cones->cones = detect_cones(point_cloud, image_taken_near(point_cloud.header.stamp));
    cones_publisher_->publish(std::move(cones));
  }

  /// @return The newest camera image if it is close enough in time to fuse, otherwise nullptr.
  const sensor_msgs::msg::Image * image_taken_near(
    const builtin_interfaces::msg::Time & point_cloud_stamp) const
  {
    if (!latest_image_) {
      return nullptr;
    }
    double age_seconds =
      (rclcpp::Time{point_cloud_stamp} - rclcpp::Time{latest_image_->header.stamp}).seconds();
    return std::abs(age_seconds) <= parameters_.max_image_age_seconds ? latest_image_.get()
                                                                      : nullptr;
  }

  /**
   * @brief Finds the cones in one LiDAR frame.
   *
   * TODO(perception): this is the function to fill in. A typical first version:
   *   1. remove the ground plane from the point cloud,
   *   2. cluster what is left and keep cone-sized clusters within max_detection_range_m,
   *   3. project each cluster into the image (when one is available) to classify its color,
   *   4. express the cone positions in base_link.
   *
   * @param point_cloud  Points in the LiDAR frame, fields x, y, z, intensity (float32).
   * @param image        Camera image taken close to the point cloud, or nullptr if none is.
   * @return             Detected cones in base_link. Empty until the detector is implemented.
   */
  std::vector<cortex_interfaces::msg::Cone> detect_cones(
    [[maybe_unused]] const sensor_msgs::msg::PointCloud2 & point_cloud,
    [[maybe_unused]] const sensor_msgs::msg::Image * image) const
  {
    // Ground plane removal
    const std::vector<Point> kAllPoints = read_points(point_cloud);

    std::vector<Point> non_ground_points;
    non_ground_points.reserve(kAllPoints.size());

    for (const Point & p : kAllPoints) {
      if (p.z >= parameters_.min_ground_z) {
        non_ground_points.push_back(p);
      }
    }

    //TODO 2.

    return {};
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  std::shared_ptr<const sensor_msgs::msg::Image> latest_image_;

  cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::ConeArray> cones_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, sensor_msgs::msg::Image> image_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, sensor_msgs::msg::PointCloud2> point_cloud_subscription_;
};

}  // namespace cortex_perception::sensor_fusion::internal

#endif  // CORTEX_PERCEPTION_SENSOR_FUSION_INTERNAL_SENSOR_FUSION_NODE_HPP
