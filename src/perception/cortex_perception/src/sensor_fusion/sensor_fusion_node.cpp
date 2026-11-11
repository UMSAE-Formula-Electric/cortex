#include "cortex_perception/sensor_fusion/sensor_fusion_node.hpp"

#include "cortex_perception/sensor_fusion/internal/sensor_fusion_node.hpp"

namespace cortex_perception::sensor_fusion
{
SensorFusionNode::SensorFusionNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::SensorFusionNode<cortex_utils::Container>>(container, options);
}

SensorFusionNode::~SensorFusionNode() = default;

std::shared_ptr<rclcpp::Node> SensorFusionNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr SensorFusionNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_perception::sensor_fusion
