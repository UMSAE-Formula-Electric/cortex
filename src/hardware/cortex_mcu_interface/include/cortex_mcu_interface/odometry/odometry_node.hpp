#ifndef CORTEX_MCU_INTERFACE__ODOMETRY__ODOMETRY_NODE_HPP_
#define CORTEX_MCU_INTERFACE__ODOMETRY__ODOMETRY_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_mcu_interface::odometry
{
namespace internal
{
template <class ContainerT>
class OdometryNode;
}  // namespace internal

/**
 * @brief Decodes steering angle, IMU and wheel speed CAN frames into the /odometry topics.
 *
 * This class only owns the node. All behaviour lives in internal/odometry_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class OdometryNode
{
public:
  explicit OdometryNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~OdometryNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::OdometryNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_mcu_interface::odometry

#endif  // CORTEX_MCU_INTERFACE__ODOMETRY__ODOMETRY_NODE_HPP_
