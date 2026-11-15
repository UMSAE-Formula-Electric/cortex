#ifndef CORTEX_LUCID_CAMERA_CAMERA_DRIVER_ARENA_DEVICE_HPP
#define CORTEX_LUCID_CAMERA_CAMERA_DRIVER_ARENA_DEVICE_HPP

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "sensor_msgs/msg/image.hpp"

namespace cortex_lucid_camera::camera_driver
{
/// How the camera is configured before streaming starts. Zero or negative means "leave as is".
struct DeviceSettings
{
  std::string serial;                // empty: use the first camera found
  std::string pixel_format{"rgb8"};  // a sensor_msgs image encoding
  std::int64_t width{0};             // [px] 0: full sensor width
  std::int64_t height{0};            // [px] 0: full sensor height
  double exposure_time_us{-1.0};     // negative: automatic exposure
  double gain_db{-1.0};              // negative: automatic gain
  double frame_rate_hz{0.0};         // 0: as fast as exposure and bandwidth allow
};

/**
 * @brief One LUCID camera, opened, configured and streaming through the ArenaSDK.
 *
 * This header is free of ArenaSDK types on purpose. The class has two implementations chosen
 * by CMake: arena_device.cpp when the ArenaSDK is installed, and arena_device_unavailable.cpp
 * otherwise, so the workspace still builds on machines without the SDK.
 */
class ArenaDevice
{
public:
  /// @throws std::runtime_error if no matching camera is connected or it rejects a setting.
  explicit ArenaDevice(const DeviceSettings & settings);
  ~ArenaDevice();

  ArenaDevice(const ArenaDevice &) = delete;
  ArenaDevice & operator=(const ArenaDevice &) = delete;

  /**
   * @brief Waits for the next frame and copies it into an image message.
   *
   * @param image    Out: size, encoding and pixel data. The header is left for the caller.
   * @param timeout  How long to wait for a frame.
   * @return false if no complete frame arrived in time.
   * @throws std::runtime_error if the camera stops responding, for example when unplugged.
   */
  bool grab(sensor_msgs::msg::Image & image, std::chrono::milliseconds timeout);

private:
  struct Handles;
  std::unique_ptr<Handles> handles_;
};

}  // namespace cortex_lucid_camera::camera_driver

#endif  // CORTEX_LUCID_CAMERA_CAMERA_DRIVER_ARENA_DEVICE_HPP
