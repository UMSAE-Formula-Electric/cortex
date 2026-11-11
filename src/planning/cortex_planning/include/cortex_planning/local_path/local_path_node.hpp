#ifndef CORTEX_PLANNING__LOCAL_PATH__LOCAL_PATH_NODE_HPP_
#define CORTEX_PLANNING__LOCAL_PATH__LOCAL_PATH_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_planning::local_path
{
namespace internal
{
template <class ContainerT>
class LocalPathNode;
}  // namespace internal

/**
 * @brief Plans the path through the cones currently around the car.
 *
 * This class only owns the node. All behaviour lives in internal/local_path_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class LocalPathNode
{
public:
  explicit LocalPathNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~LocalPathNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::LocalPathNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_planning::local_path

#endif  // CORTEX_PLANNING__LOCAL_PATH__LOCAL_PATH_NODE_HPP_
