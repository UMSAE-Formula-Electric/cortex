#include "cortex_control/mpc/mpc_node.hpp"

#include "cortex_control/mpc/internal/mpc_node.hpp"

namespace cortex_control::mpc
{
MpcNode::MpcNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::MpcNode<cortex_utils::Container>>(container, options);
}

MpcNode::~MpcNode() = default;

std::shared_ptr<rclcpp::Node> MpcNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MpcNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_control::mpc
