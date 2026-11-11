#include "cortex_mcu_interface/odometry/odometry_node.hpp"

#include "cortex_mcu_interface/odometry/internal/odometry_node.hpp"

namespace cortex_mcu_interface::odometry
{
OdometryNode::OdometryNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::OdometryNode<cortex_utils::Container>>(container, options);
}

OdometryNode::~OdometryNode() = default;

std::shared_ptr<rclcpp::Node> OdometryNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr OdometryNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_mcu_interface::odometry
