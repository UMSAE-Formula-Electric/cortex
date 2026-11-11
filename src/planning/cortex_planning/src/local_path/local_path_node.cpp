#include "cortex_planning/local_path/local_path_node.hpp"

#include "cortex_planning/local_path/internal/local_path_node.hpp"

namespace cortex_planning::local_path
{
LocalPathNode::LocalPathNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::LocalPathNode<cortex_utils::Container>>(container, options);
}

LocalPathNode::~LocalPathNode() = default;

std::shared_ptr<rclcpp::Node> LocalPathNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr LocalPathNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_planning::local_path
