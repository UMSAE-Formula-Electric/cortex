#ifndef CORTEX_LUCID_CAMERA_CAMERA_DRIVER_CAMERA_DRIVER_NODE_HPP
#define CORTEX_LUCID_CAMERA_CAMERA_DRIVER_CAMERA_DRIVER_NODE_HPP

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_lucid_camera::camera_driver
{
class ArenaDevice;

namespace internal
{
template <class ContainerT, class DeviceT>
class CameraDriverNode;
}  // namespace internal

/**
 * @brief Streams images from a LUCID camera through the ArenaSDK onto /color/image_raw.
 *
 * This class only owns the node. All behaviour lives in internal/camera_driver_node.hpp, which
 * is a template on the ROS container and on the camera device so that unit tests can run it
 * without a ROS graph and without a camera.
 */
class CameraDriverNode
{
public:
  explicit CameraDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CameraDriverNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::CameraDriverNode<cortex_utils::Container, ArenaDevice>> implementation_;
};

}  // namespace cortex_lucid_camera::camera_driver

#endif  // CORTEX_LUCID_CAMERA_CAMERA_DRIVER_CAMERA_DRIVER_NODE_HPP
