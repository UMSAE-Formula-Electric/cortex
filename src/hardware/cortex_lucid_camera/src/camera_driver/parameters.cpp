#include "cortex_lucid_camera/camera_driver/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_lucid_camera::camera_driver
{
Parameters::Parameters(rclcpp::Node & node)
: frame_id{cortex_utils::declare_parameter(
    node, "frame_id", "camera", "Coordinate frame written into the image header.")}
{
  device_settings.serial = cortex_utils::declare_parameter(
    node, "serial", "",
    "Serial number of the camera to open, as a quoted string. Empty opens the first camera "
    "found.");

  device_settings.pixel_format = cortex_utils::declare_parameter(
    node, "pixel_format", "rgb8",
    "Image encoding: rgb8, bgr8, mono8, bayer_rggb8, bayer_bggr8, bayer_gbrg8 or bayer_grbg8. "
    "A Bayer encoding is a third of the size of rgb8 and leaves the color conversion to the "
    "consumer.");

  device_settings.width = cortex_utils::declare_parameter(
    node, "width", 0, "Image width [px]. 0 keeps the camera's full sensor width.",
    cortex_utils::ParameterRange{0.0, 10000.0});

  device_settings.height = cortex_utils::declare_parameter(
    node, "height", 0, "Image height [px]. 0 keeps the camera's full sensor height.",
    cortex_utils::ParameterRange{0.0, 10000.0});

  device_settings.exposure_time_us = cortex_utils::declare_parameter(
    node, "exposure_time_us", -1.0,
    "Fixed exposure time [us]. A negative value leaves the camera on automatic exposure.");

  device_settings.gain_db = cortex_utils::declare_parameter(
    node, "gain_db", -1.0,
    "Fixed analog gain [dB]. A negative value leaves the camera on automatic gain.");

  device_settings.frame_rate_hz = cortex_utils::declare_parameter(
    node, "frame_rate_hz", 0.0,
    "Frame rate limit [Hz]. 0 lets the camera run as fast as exposure and bandwidth allow.",
    cortex_utils::ParameterRange{0.0, 1000.0});
}

}  // namespace cortex_lucid_camera::camera_driver
