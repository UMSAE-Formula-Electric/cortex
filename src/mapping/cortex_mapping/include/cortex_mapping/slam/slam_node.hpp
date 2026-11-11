#ifndef CORTEX_MAPPING__SLAM__SLAM_NODE_HPP_
#define CORTEX_MAPPING__SLAM__SLAM_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_mapping::slam
{
namespace internal
{
template <class ContainerT>
class SlamNode;
}  // namespace internal

/**
 * @brief Builds the cone map from /perception/cones and localizes the car in it.
 *
 * This class only owns the node. All behaviour lives in internal/slam_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class SlamNode
{
public:
  explicit SlamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SlamNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::SlamNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_mapping::slam

#endif  // CORTEX_MAPPING__SLAM__SLAM_NODE_HPP_
