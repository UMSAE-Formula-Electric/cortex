#ifndef CORTEX_MCU_INTERFACE__THROTTLE_CONTROL__THROTTLE_CONTROL_NODE_HPP_
#define CORTEX_MCU_INTERFACE__THROTTLE_CONTROL__THROTTLE_CONTROL_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_mcu_interface::throttle_control
{
namespace internal
{
template <class ContainerT>
class ThrottleControlNode;
}  // namespace internal

/**
 * @brief Turns /control/throttle into motor and brake CAN frames, with a command watchdog.
 *
 * This class only owns the node. All behaviour lives in internal/throttle_control_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class ThrottleControlNode
{
public:
  explicit ThrottleControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ThrottleControlNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::ThrottleControlNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_mcu_interface::throttle_control

#endif  // CORTEX_MCU_INTERFACE__THROTTLE_CONTROL__THROTTLE_CONTROL_NODE_HPP_
