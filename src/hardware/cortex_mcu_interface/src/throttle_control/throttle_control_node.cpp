#include "cortex_mcu_interface/throttle_control/throttle_control_node.hpp"

#include "cortex_mcu_interface/throttle_control/internal/throttle_control_node.hpp"

namespace cortex_mcu_interface::throttle_control
{
ThrottleControlNode::ThrottleControlNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::ThrottleControlNode<cortex_utils::Container>>(container, options);
}

ThrottleControlNode::~ThrottleControlNode() = default;

std::shared_ptr<rclcpp::Node> ThrottleControlNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr ThrottleControlNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_mcu_interface::throttle_control
