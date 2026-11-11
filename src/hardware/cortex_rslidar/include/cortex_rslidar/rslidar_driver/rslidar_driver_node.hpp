#ifndef CORTEX_RSLIDAR__RSLIDAR_DRIVER__RSLIDAR_DRIVER_NODE_HPP_
#define CORTEX_RSLIDAR__RSLIDAR_DRIVER__RSLIDAR_DRIVER_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_rslidar::rslidar_driver
{
namespace internal
{
template <class ContainerT>
class RslidarDriverNode;
}  // namespace internal

/**
 * @brief Decodes RoboSense M1 / M1 Plus UDP packets into point clouds on /rslidar_points.
 *
 * This class only owns the node. All behaviour lives in internal/rslidar_driver_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class RslidarDriverNode
{
public:
  explicit RslidarDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~RslidarDriverNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::RslidarDriverNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_rslidar::rslidar_driver

#endif  // CORTEX_RSLIDAR__RSLIDAR_DRIVER__RSLIDAR_DRIVER_NODE_HPP_
