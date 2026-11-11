#include "cortex_mapping/slam/slam_node.hpp"

#include "cortex_mapping/slam/internal/slam_node.hpp"

namespace cortex_mapping::slam
{
SlamNode::SlamNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::SlamNode<cortex_utils::Container>>(container, options);
}

SlamNode::~SlamNode() = default;

std::shared_ptr<rclcpp::Node> SlamNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr SlamNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_mapping::slam
