#include "cortex_mapping/initial_pose_guess/initial_pose_guess_node.hpp"

#include "cortex_mapping/initial_pose_guess/internal/initial_pose_guess_node.hpp"

namespace cortex_mapping::initial_pose_guess
{
InitialPoseGuessNode::InitialPoseGuessNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::InitialPoseGuessNode<cortex_utils::Container>>(container, options);
}

InitialPoseGuessNode::~InitialPoseGuessNode() = default;

std::shared_ptr<rclcpp::Node> InitialPoseGuessNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr
InitialPoseGuessNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_mapping::initial_pose_guess
