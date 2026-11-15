#ifndef CORTEX_RSLIDAR_RSLIDAR_DRIVER_PARAMETERS_HPP
#define CORTEX_RSLIDAR_RSLIDAR_DRIVER_PARAMETERS_HPP

#include <string>

#include "rclcpp/rclcpp.hpp"

namespace cortex_rslidar::rslidar_driver
{
/**
 * @brief Declares and reads the parameters of the rslidar_driver node.
 *
 * Driver parameters are read once at startup. They are used from the receive thread, so they
 * are deliberately not refreshed at runtime: restart the pipeline to change them.
 */
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  int msop_port{};
  std::string frame_id;
  double min_distance_m{};
  double max_distance_m{};
  bool use_lidar_clock{};
};
}  // namespace cortex_rslidar::rslidar_driver

#endif  // CORTEX_RSLIDAR_RSLIDAR_DRIVER_PARAMETERS_HPP
