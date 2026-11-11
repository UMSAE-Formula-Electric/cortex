#include "cortex_planning/global_path/global_path_node.hpp"

#include "cortex_planning/global_path/internal/global_path_node.hpp"

namespace cortex_planning::global_path
{
GlobalPathNode::GlobalPathNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::GlobalPathNode<cortex_utils::Container>>(container, options);
}

GlobalPathNode::~GlobalPathNode() = default;

std::shared_ptr<rclcpp::Node> GlobalPathNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr GlobalPathNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_planning::global_path
