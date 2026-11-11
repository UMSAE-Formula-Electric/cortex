#include "cortex_mcu_interface/steer_control/steer_control_node.hpp"

#include "cortex_mcu_interface/steer_control/internal/steer_control_node.hpp"

namespace cortex_mcu_interface::steer_control
{
SteerControlNode::SteerControlNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::SteerControlNode<cortex_utils::Container>>(container, options);
}

SteerControlNode::~SteerControlNode() = default;

std::shared_ptr<rclcpp::Node> SteerControlNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr SteerControlNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_mcu_interface::steer_control
