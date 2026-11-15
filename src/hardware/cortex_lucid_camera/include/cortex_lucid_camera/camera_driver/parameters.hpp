#ifndef CORTEX_LUCID_CAMERA_CAMERA_DRIVER_PARAMETERS_HPP
#define CORTEX_LUCID_CAMERA_CAMERA_DRIVER_PARAMETERS_HPP

#include <string>

#include "cortex_lucid_camera/camera_driver/arena_device.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_lucid_camera::camera_driver
{
/**
 * @brief Declares and reads the parameters of the lucid_camera_driver node.
 *
 * Driver parameters are read once at startup. They are used from the capture thread and most
 * of them cannot be changed while the camera is streaming, so they are deliberately not
 * refreshed at runtime: restart the pipeline to change them.
 */
class Parameters
{
public:
  explicit Parameters(rclcpp::Node & node);

  std::string frame_id;
  DeviceSettings device_settings;
};
}  // namespace cortex_lucid_camera::camera_driver

#endif  // CORTEX_LUCID_CAMERA_CAMERA_DRIVER_PARAMETERS_HPP
