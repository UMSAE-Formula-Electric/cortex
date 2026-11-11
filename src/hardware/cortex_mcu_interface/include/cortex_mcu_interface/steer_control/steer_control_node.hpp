#ifndef CORTEX_MCU_INTERFACE__STEER_CONTROL__STEER_CONTROL_NODE_HPP_
#define CORTEX_MCU_INTERFACE__STEER_CONTROL__STEER_CONTROL_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_mcu_interface::steer_control
{
namespace internal
{
template <class ContainerT>
class SteerControlNode;
}  // namespace internal

/**
 * @brief Turns /control/steer into steering actuator CAN frames, with a command watchdog.
 *
 * This class only owns the node. All behaviour lives in internal/steer_control_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class SteerControlNode
{
public:
  explicit SteerControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SteerControlNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::SteerControlNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_mcu_interface::steer_control

#endif  // CORTEX_MCU_INTERFACE__STEER_CONTROL__STEER_CONTROL_NODE_HPP_
