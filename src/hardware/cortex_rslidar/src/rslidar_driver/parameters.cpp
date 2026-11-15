#include "cortex_rslidar/rslidar_driver/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_rslidar::rslidar_driver
{
Parameters::Parameters(rclcpp::Node & node)
: msop_port{cortex_utils::declare_parameter(
    node, "msop_port", 6699,
    "UDP port the sensor sends its point data (MSOP) packets to. Must match the sensor's own "
    "configuration.",
    cortex_utils::ParameterRange{1024.0, 65535.0})},
  frame_id{cortex_utils::declare_parameter(
    node, "frame_id", "rslidar", "Coordinate frame written into the point cloud header.")},
  min_distance_m{cortex_utils::declare_parameter(
    node, "min_distance_m", 0.2, "Returns closer than this are dropped [m].",
    cortex_utils::ParameterRange{0.0, 10.0})},
  max_distance_m{cortex_utils::declare_parameter(
    node, "max_distance_m", 200.0, "Returns farther than this are dropped [m].",
    cortex_utils::ParameterRange{1.0, 300.0})},
  use_lidar_clock{cortex_utils::declare_parameter(
    node, "use_lidar_clock", false,
    "Stamp point clouds with the sensor's clock instead of the time the first packet of the "
    "scan was received. Enable only when the sensor is time-synced (PTP or GPS).")}
{
}

}  // namespace cortex_rslidar::rslidar_driver
