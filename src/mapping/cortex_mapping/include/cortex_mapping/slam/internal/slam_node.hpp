#ifndef CORTEX_MAPPING_SLAM_INTERNAL_SLAM_NODE_HPP
#define CORTEX_MAPPING_SLAM_INTERNAL_SLAM_NODE_HPP

#include <cmath>
#include <memory>
#include <utility>

#include "cortex_interfaces/msg/cone.hpp"
#include "cortex_interfaces/msg/cone_array.hpp"
#include "cortex_mapping/slam/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace cortex_mapping::slam::internal
{
/**
 * @brief Implementation of the slam node.
 *
 * Subscribes   /perception/cones    cortex_interfaces/ConeArray   (base_link)
 *              /path/finished       std_msgs/Bool
 * Publishes    /slam/map/global     cortex_interfaces/ConeArray   (map)
 *              /slam/map/local      cortex_interfaces/ConeArray   (base_link)
 *              /slam/state          nav_msgs/Odometry             (map -> base_link)
 *
 * Cone detections set the pace: all three outputs are published once per /perception/cones
 * message. When /path/finished reports that the track is closed the map is frozen and the node
 * only localizes.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class SlamNode
{
public:
  SlamNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("slam", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    global_map_publisher_{container.template create_publisher<cortex_interfaces::msg::ConeArray>(
      *node_, cortex_utils::topics::kSlamMapGlobal, cortex_utils::qos::latest())},
    local_map_publisher_{container.template create_publisher<cortex_interfaces::msg::ConeArray>(
      *node_, cortex_utils::topics::kSlamMapLocal, cortex_utils::qos::latest())},
    state_publisher_{container.template create_publisher<nav_msgs::msg::Odometry>(
      *node_, cortex_utils::topics::kSlamState, cortex_utils::qos::latest())},
    cones_subscription_{container.template create_subscription<cortex_interfaces::msg::ConeArray>(
      *node_, cortex_utils::topics::kPerceptionCones, cortex_utils::qos::latest(),
      [this](const std::shared_ptr<const cortex_interfaces::msg::ConeArray> & observed_cones) {
        on_observed_cones(*observed_cones);
      })},
    path_finished_subscription_{container.template create_subscription<std_msgs::msg::Bool>(
      *node_, cortex_utils::topics::kPathFinished, cortex_utils::qos::latest(),
      [this](const std::shared_ptr<const std_msgs::msg::Bool> & path_finished) {
        on_path_finished(path_finished->data);
      })}
  {
    global_map_.header.frame_id = cortex_utils::frames::kMap;
    state_.header.frame_id = cortex_utils::frames::kMap;
    state_.child_frame_id = cortex_utils::frames::kBaseLink;
    state_.pose.pose.orientation.w = 1.0;
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_observed_cones(const cortex_interfaces::msg::ConeArray & observed_cones)
  {
    global_map_.header.stamp = observed_cones.header.stamp;
    state_.header.stamp = observed_cones.header.stamp;
    update_map_and_state(observed_cones);

    state_publisher_->publish(state_);
    global_map_publisher_->publish(global_map_);
    local_map_publisher_->publish(make_local_map(observed_cones));
  }

  void on_path_finished(bool track_is_closed)
  {
    if (track_is_closed && map_is_growing_) {
      map_is_growing_ = false;
      RCLCPP_INFO(
        node_->get_logger(), "Track closed with %zu cones: map frozen, localizing only.",
        global_map_.cones.size());
    }
  }

  /**
   * @brief Folds one set of observed cones into the map and updates the car's pose.
   *
   * TODO(mapping): this is the function to fill in. A typical first version:
   *   1. transform the observed cones from base_link into the map using state_,
   *   2. match each one to a mapped cone within association_distance_m,
   *   3. correct state_ from the matches (EKF, graph or scan matching),
   *   4. while map_is_growing_, add the unmatched cones to global_map_.
   *
   * @param observed_cones  Cones seen in the latest sensor frame, in base_link.
   */
  void update_map_and_state(
    [[maybe_unused]] const cortex_interfaces::msg::ConeArray & observed_cones)
  {
  }

  /**
   * @brief Selects the cones around the car for the local planner.
   *
   * TODO(mapping): replace the pass-through below with mapped cones from global_map_ transformed
   * into base_link, so the planner also sees cones the sensors lost sight of.
   */
  std::unique_ptr<cortex_interfaces::msg::ConeArray> make_local_map(
    const cortex_interfaces::msg::ConeArray & observed_cones) const
  {
    auto local_map = std::make_unique<cortex_interfaces::msg::ConeArray>();
    local_map->header = observed_cones.header;
    for (const cortex_interfaces::msg::Cone & cone : observed_cones.cones) {
      if (std::hypot(cone.position.x, cone.position.y) <= parameters_.local_map_range_m) {
        local_map->cones.push_back(cone);
      }
    }
    return local_map;
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  cortex_interfaces::msg::ConeArray global_map_;
  nav_msgs::msg::Odometry state_;
  bool map_is_growing_{true};

  cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::ConeArray> global_map_publisher_;
  cortex_utils::PublisherOf<ContainerT, cortex_interfaces::msg::ConeArray> local_map_publisher_;
  cortex_utils::PublisherOf<ContainerT, nav_msgs::msg::Odometry> state_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::ConeArray> cones_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, std_msgs::msg::Bool> path_finished_subscription_;
};

}  // namespace cortex_mapping::slam::internal

#endif  // CORTEX_MAPPING_SLAM_INTERNAL_SLAM_NODE_HPP
