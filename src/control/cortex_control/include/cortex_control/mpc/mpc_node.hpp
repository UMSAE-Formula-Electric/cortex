#ifndef CORTEX_CONTROL__MPC__MPC_NODE_HPP_
#define CORTEX_CONTROL__MPC__MPC_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_control::mpc
{
namespace internal
{
template <class ContainerT>
class MpcNode;
}  // namespace internal

/**
 * @brief Tracks the planned path and publishes steering and throttle commands at a fixed rate.
 *
 * This class only owns the node. All behaviour lives in internal/mpc_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class MpcNode
{
public:
  explicit MpcNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MpcNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::MpcNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_control::mpc

#endif  // CORTEX_CONTROL__MPC__MPC_NODE_HPP_
