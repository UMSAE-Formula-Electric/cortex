#include "cortex_rslidar/rslidar_driver/rslidar_driver_node.hpp"

#include "cortex_rslidar/rslidar_driver/internal/rslidar_driver_node.hpp"

namespace cortex_rslidar::rslidar_driver
{
RslidarDriverNode::RslidarDriverNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::RslidarDriverNode<cortex_utils::Container>>(container, options);
}

RslidarDriverNode::~RslidarDriverNode() = default;

std::shared_ptr<rclcpp::Node> RslidarDriverNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr RslidarDriverNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_rslidar::rslidar_driver
