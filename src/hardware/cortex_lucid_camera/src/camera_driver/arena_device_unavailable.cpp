// Compiled instead of arena_device.cpp when the ArenaSDK is not installed on the build machine.
// The camera node still builds and runs, but every attempt to open a camera fails with a clear
// message, so the rest of the pipeline can be developed and tested without the SDK.

#include <stdexcept>

#include "cortex_lucid_camera/camera_driver/arena_device.hpp"

namespace cortex_lucid_camera::camera_driver
{
struct ArenaDevice::Handles
{
};

ArenaDevice::ArenaDevice(const DeviceSettings &)
{
  throw std::runtime_error{
    "cortex_lucid_camera was built without the ArenaSDK. Install the ArenaSDK on this machine "
    "and rebuild the package to use a camera."};
}

ArenaDevice::~ArenaDevice() = default;

bool ArenaDevice::grab(sensor_msgs::msg::Image &, std::chrono::milliseconds)
{
  return false;
}

}  // namespace cortex_lucid_camera::camera_driver
