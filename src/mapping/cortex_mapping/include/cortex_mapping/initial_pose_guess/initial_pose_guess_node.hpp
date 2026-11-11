#ifndef CORTEX_MAPPING__INITIAL_POSE_GUESS__INITIAL_POSE_GUESS_NODE_HPP_
#define CORTEX_MAPPING__INITIAL_POSE_GUESS__INITIAL_POSE_GUESS_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_mapping::initial_pose_guess
{
namespace internal
{
template <class ContainerT>
class InitialPoseGuessNode;
}  // namespace internal

/**
 * @brief Estimates the car's motion from the /odometry topics and publishes it on /slam/pose_guess.
 *
 * This class only owns the node. All behaviour lives in internal/initial_pose_guess_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class InitialPoseGuessNode
{
public:
  explicit InitialPoseGuessNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~InitialPoseGuessNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::InitialPoseGuessNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_mapping::initial_pose_guess

#endif  // CORTEX_MAPPING__INITIAL_POSE_GUESS__INITIAL_POSE_GUESS_NODE_HPP_
