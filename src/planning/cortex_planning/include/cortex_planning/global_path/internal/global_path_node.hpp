#ifndef CORTEX_PLANNING__GLOBAL_PATH__INTERNAL__GLOBAL_PATH_NODE_HPP_
#define CORTEX_PLANNING__GLOBAL_PATH__INTERNAL__GLOBAL_PATH_NODE_HPP_

#include <memory>
#include <utility>
#include <vector>

#include "cortex_planning/global_path/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/frames.hpp"
#include "cortex_utils/parameters.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/topics.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace cortex_planning::global_path::internal
{
/**
 * @brief Implementation of the global_path node.
 *
 * Subscribes   /slam/pose_guess    nav_msgs/Odometry
 * Publishes    /path/global        nav_msgs/Path       (map)
 *              /path/finished      std_msgs/Bool       true once the track is closed
 *
 * Pose guesses set the pace: both outputs are published once per /slam/pose_guess message.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 */
template <class ContainerT>
class GlobalPathNode
{
public:
  GlobalPathNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("global_path", options)},
    parameters_{*node_},
    parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }},
    global_path_publisher_{container.template create_publisher<nav_msgs::msg::Path>(
      *node_, cortex_utils::topics::kPathGlobal, cortex_utils::qos::latest())},
    path_finished_publisher_{container.template create_publisher<std_msgs::msg::Bool>(
      *node_, cortex_utils::topics::kPathFinished, cortex_utils::qos::latest())},
    pose_guess_subscription_{container.template create_subscription<nav_msgs::msg::Odometry>(
      *node_, cortex_utils::topics::kSlamPoseGuess, cortex_utils::qos::latest(),
      [this](std::shared_ptr<const nav_msgs::msg::Odometry> pose_guess) {
        on_pose_guess(*pose_guess);
      })}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  void on_pose_guess(const nav_msgs::msg::Odometry & pose_guess)
  {
    auto global_path = std::make_unique<nav_msgs::msg::Path>();
    global_path->header.stamp = pose_guess.header.stamp;
    global_path->header.frame_id = cortex_utils::frames::kMap;
    global_path->poses = plan_global_path(pose_guess);
    global_path_publisher_->publish(std::move(global_path));

    auto path_finished = std::make_unique<std_msgs::msg::Bool>();
    path_finished->data = track_is_closed(pose_guess);
    path_finished_publisher_->publish(std::move(path_finished));
  }

  /**
   * @brief Plans the path around the whole track.
   *
   * TODO(planning): this is the function to fill in. A typical first version records the line
   * driven on the first lap and replays it. A later version optimizes a racing line through the
   * mapped cones, which needs a subscription to /slam/map/global (see docs/architecture.md,
   * "Where the code and the drawing differ").
   *
   * @return Poses in the map frame, ordered along the driving direction. Empty until implemented.
   */
  std::vector<geometry_msgs::msg::PoseStamped> plan_global_path(
    [[maybe_unused]] const nav_msgs::msg::Odometry & pose_guess) const
  {
    return {};
  }

  /**
   * @brief Decides whether the car has driven a full lap.
   *
   * TODO(planning): return true once the car has travelled min_lap_length_m and is back within
   * closure_distance_m of its start pose. SLAM freezes the map when this turns true.
   */
  bool track_is_closed([[maybe_unused]] const nav_msgs::msg::Odometry & pose_guess) const
  {
    return false;
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::ParameterRefresh parameter_refresh_;

  cortex_utils::PublisherOf<ContainerT, nav_msgs::msg::Path> global_path_publisher_;
  cortex_utils::PublisherOf<ContainerT, std_msgs::msg::Bool> path_finished_publisher_;
  cortex_utils::SubscriptionOf<ContainerT, nav_msgs::msg::Odometry> pose_guess_subscription_;
};

}  // namespace cortex_planning::global_path::internal

#endif  // CORTEX_PLANNING__GLOBAL_PATH__INTERNAL__GLOBAL_PATH_NODE_HPP_
