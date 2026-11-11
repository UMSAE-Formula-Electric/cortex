#ifndef CORTEX_PLANNING__GLOBAL_PATH__GLOBAL_PATH_NODE_HPP_
#define CORTEX_PLANNING__GLOBAL_PATH__GLOBAL_PATH_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_planning::global_path
{
namespace internal
{
template <class ContainerT>
class GlobalPathNode;
}  // namespace internal

/**
 * @brief Plans the path around the whole track and reports when the track is closed.
 *
 * This class only owns the node. All behaviour lives in internal/global_path_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class GlobalPathNode
{
public:
  explicit GlobalPathNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~GlobalPathNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::GlobalPathNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_planning::global_path

#endif  // CORTEX_PLANNING__GLOBAL_PATH__GLOBAL_PATH_NODE_HPP_
