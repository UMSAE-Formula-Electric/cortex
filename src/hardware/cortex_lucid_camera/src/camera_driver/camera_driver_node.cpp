#include "cortex_lucid_camera/camera_driver/camera_driver_node.hpp"

#include "cortex_lucid_camera/camera_driver/arena_device.hpp"
#include "cortex_lucid_camera/camera_driver/internal/camera_driver_node.hpp"

namespace cortex_lucid_camera::camera_driver
{
CameraDriverNode::CameraDriverNode(const rclcpp::NodeOptions & options)
{
  cortex_utils::Container container;
  implementation_ =
    std::make_unique<internal::CameraDriverNode<cortex_utils::Container, ArenaDevice>>(
      container, options);
}

CameraDriverNode::~CameraDriverNode() = default;

std::shared_ptr<rclcpp::Node> CameraDriverNode::get_node()
{
  return implementation_->get_node();
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr CameraDriverNode::get_node_base_interface()
{
  return implementation_->get_node()->get_node_base_interface();
}

}  // namespace cortex_lucid_camera::camera_driver
