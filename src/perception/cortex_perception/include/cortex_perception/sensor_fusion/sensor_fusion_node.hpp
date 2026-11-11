#ifndef CORTEX_PERCEPTION__SENSOR_FUSION__SENSOR_FUSION_NODE_HPP_
#define CORTEX_PERCEPTION__SENSOR_FUSION__SENSOR_FUSION_NODE_HPP_

#include <memory>

#include "cortex_utils/container.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_perception::sensor_fusion
{
namespace internal
{
template <class ContainerT>
class SensorFusionNode;
}  // namespace internal

/**
 * @brief Fuses the camera image and the LiDAR point cloud into cone detections on /perception/cones.
 *
 * This class only owns the node. All behaviour lives in internal/sensor_fusion_node.hpp, which is a
 * template on the ROS container so that unit tests can run it without a ROS graph.
 */
class SensorFusionNode
{
public:
  explicit SensorFusionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SensorFusionNode();

  std::shared_ptr<rclcpp::Node> get_node();
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface();

private:
  std::unique_ptr<internal::SensorFusionNode<cortex_utils::Container>> implementation_;
};

}  // namespace cortex_perception::sensor_fusion

#endif  // CORTEX_PERCEPTION__SENSOR_FUSION__SENSOR_FUSION_NODE_HPP_
