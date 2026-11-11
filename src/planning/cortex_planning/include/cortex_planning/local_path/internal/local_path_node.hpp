#ifndef CORTEX_PLANNING__LOCAL_PATH__INTERNAL__LOCAL_PATH_NODE_HPP_
#define CORTEX_PLANNING__LOCAL_PATH__INTERNAL__LOCAL_PATH_NODE_HPP_

#include <memory>
#include <utility>
#include <vector>

#include "cortex_interfaces/msg/cone_array.hpp"
#include "cortex_planning/local_path/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_planning::local_path::internal
{
/**
 * @brief Implementation of the local_path node.
 *
 * Subscribes   /slam/map/local    cortex_interfaces/ConeArray   (base_link)
 *              /slam/state        nav_msgs/Odometry             (map -> base_link)
 * Publishes    /path/local        nav_msgs/Path                 (same frame as the local map)
 *
 * The local map sets the pace: one path is published per /slam/map/local message.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class LocalPathNode
{
public:
  LocalPathNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("local_path", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    local_path_publisher_{container.template create_publisher<nav_msgs::msg::Path>(
      *node_, cortex_utils::topics::kPathLocal, cortex_utils::qos::latest())},
    local_map_subscription_{
      container.template create_subscription<cortex_interfaces::msg::ConeArray>(
        *node_, cortex_utils::topics::kSlamMapLocal, cortex_utils::qos::latest(),
        [this](std::shared_ptr<const cortex_interfaces::msg::ConeArray> local_map) {
          on_local_map(*local_map);
        })},
    state_subscription_{container.template create_subscription<nav_msgs::msg::Odometry>(
      *node_, cortex_utils::topics::kSlamState, cortex_utils::qos::latest(),
      [this](std::shared_ptr<const nav_msgs::msg::Odometry> state) {
        latest_state_ = std::move(state);
      })}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_local_map(const cortex_interfaces::msg::ConeArray & local_map)
  {
    auto local_path = std::make_unique<nav_msgs::msg::Path>();
    local_path->header = local_map.header;
    local_path->poses = plan_local_path(local_map);
    local_path_publisher_->publish(std::move(local_path));
  }

  /**
   * @brief Plans a path through the cones currently around the car.
   *
   * TODO(planning): this is the function to fill in. A typical first version:
   *   1. triangulate the cones (Delaunay),
   *   2. keep the midpoints of edges that join a blue cone to a yellow cone,
   *   3. order the midpoints from the car outward up to lookahead_distance_m,
   *   4. resample the line every path_point_spacing_m.
   * latest_state_ holds the car's speed for speed-dependent lookahead. It is nullptr until
   * SLAM has published once.
   *
   * @param local_map  Cones around the car, in base_link.
   * @return           Poses in the frame of local_map, starting at the car. Empty until
   *                   implemented.
   */
  std::vector<geometry_msgs::msg::PoseStamped> plan_local_path(
    [[maybe_unused]] const cortex_interfaces::msg::ConeArray & local_map) const
  {
    return {};
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  std::shared_ptr<const nav_msgs::msg::Odometry> latest_state_;

  cortex_utils::PublisherOf<ContainerT, nav_msgs::msg::Path> local_path_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, cortex_interfaces::msg::ConeArray>
    local_map_subscription_;
  cortex_utils::SubscriptionOf<ContainerT, nav_msgs::msg::Odometry> state_subscription_;
};

}  // namespace cortex_planning::local_path::internal

#endif  // CORTEX_PLANNING__LOCAL_PATH__INTERNAL__LOCAL_PATH_NODE_HPP_
