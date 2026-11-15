#include "cortex_lucid_camera/camera_driver/arena_device.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "ArenaApi.h"

namespace cortex_lucid_camera::camera_driver
{
namespace
{
constexpr std::uint64_t kDiscoveryTimeoutMs = 100;

struct PixelFormat
{
  std::string_view ros_encoding;  // name used in sensor_msgs/Image
  const char * camera_name;       // name used by the camera (GenICam PFNC)
};

constexpr std::array<PixelFormat, 7> kPixelFormats{{
  {"rgb8", "RGB8"},
  {"bgr8", "BGR8"},
  {"mono8", "Mono8"},
  {"bayer_rggb8", "BayerRG8"},
  {"bayer_bggr8", "BayerBG8"},
  {"bayer_gbrg8", "BayerGB8"},
  {"bayer_grbg8", "BayerGR8"},
}};

const char * camera_pixel_format(const std::string & ros_encoding)
{
  const auto * match = std::find_if(
    kPixelFormats.begin(), kPixelFormats.end(),
    [&](const PixelFormat & format) { return format.ros_encoding == ros_encoding; });
  if (match == kPixelFormats.end()) {
    throw std::runtime_error{"unsupported pixel_format '" + ros_encoding + "'"};
  }
  return match->camera_name;
}

std::runtime_error sdk_error(const char * action, GenICam::GenericException & exception)
{
  return std::runtime_error{std::string{"ArenaSDK failed to "} + action + ": " + exception.what()};
}
}  // namespace

struct ArenaDevice::Handles
{
  Arena::ISystem * system{nullptr};
  Arena::IDevice * device{nullptr};
  bool streaming{false};
  std::string ros_encoding;

  ~Handles()
  {
    try {
      if (device != nullptr) {
        if (streaming) {
          device->StopStream();
        }
        system->DestroyDevice(device);
      }
      if (system != nullptr) {
        Arena::CloseSystem(system);
      }
    } catch (GenICam::GenericException &) {
      // Nothing useful can be done about a failure while releasing the camera.
    }
  }

  void open(const std::string & serial)
  {
    system = Arena::OpenSystem();
    system->UpdateDevices(kDiscoveryTimeoutMs);
    std::vector<Arena::DeviceInfo> device_infos = system->GetDevices();

    const auto selected =
      std::find_if(device_infos.begin(), device_infos.end(), [&](Arena::DeviceInfo & device_info) {
        return serial.empty() || serial == device_info.SerialNumber().c_str();
      });
    if (selected == device_infos.end()) {
      throw std::runtime_error{
        serial.empty() ? std::string{"no LUCID camera found on the network"}
                       : "no LUCID camera with serial " + serial + " found"};
    }
    device = system->CreateDevice(*selected);
  }

  void configure(const DeviceSettings & settings)
  {
    GenApi::INodeMap * node_map = device->GetNodeMap();

    // Start from the factory profile so settings left over from another tool cannot leak in.
    Arena::SetNodeValue<GenICam::gcstring>(node_map, "UserSetSelector", "Default");
    Arena::ExecuteNode(node_map, "UserSetLoad");
    Arena::SetNodeValue<GenICam::gcstring>(node_map, "TriggerMode", "Off");

    Arena::SetNodeValue<GenICam::gcstring>(
      node_map, "PixelFormat", camera_pixel_format(settings.pixel_format));
    ros_encoding = settings.pixel_format;

    if (settings.width > 0) {
      Arena::SetNodeValue<int64_t>(node_map, "Width", settings.width);
    }
    if (settings.height > 0) {
      Arena::SetNodeValue<int64_t>(node_map, "Height", settings.height);
    }
    if (settings.exposure_time_us > 0.0) {
      Arena::SetNodeValue<GenICam::gcstring>(node_map, "ExposureAuto", "Off");
      Arena::SetNodeValue<double>(node_map, "ExposureTime", settings.exposure_time_us);
    }
    if (settings.gain_db >= 0.0) {
      Arena::SetNodeValue<GenICam::gcstring>(node_map, "GainAuto", "Off");
      Arena::SetNodeValue<double>(node_map, "Gain", settings.gain_db);
    }
    if (settings.frame_rate_hz > 0.0) {
      Arena::SetNodeValue<bool>(node_map, "AcquisitionFrameRateEnable", true);
      Arena::SetNodeValue<double>(node_map, "AcquisitionFrameRate", settings.frame_rate_hz);
    }

    // Perception wants the newest frame, never a backlog: drop frames the node did not fetch.
    GenApi::INodeMap * stream_node_map = device->GetTLStreamNodeMap();
    Arena::SetNodeValue<GenICam::gcstring>(
      stream_node_map, "StreamBufferHandlingMode", "NewestOnly");
    Arena::SetNodeValue<bool>(stream_node_map, "StreamAutoNegotiatePacketSize", true);
    Arena::SetNodeValue<bool>(stream_node_map, "StreamPacketResendEnable", true);
  }
};

ArenaDevice::ArenaDevice(const DeviceSettings & settings) : handles_{std::make_unique<Handles>()}
{
  try {
    handles_->open(settings.serial);
    handles_->configure(settings);
    handles_->device->StartStream();
    handles_->streaming = true;
  } catch (GenICam::GenericException & exception) {
    throw sdk_error("open the camera", exception);
  }
}

ArenaDevice::~ArenaDevice() = default;

bool ArenaDevice::grab(sensor_msgs::msg::Image & image, std::chrono::milliseconds timeout)
{
  Arena::IImage * frame = nullptr;
  try {
    frame = handles_->device->GetImage(static_cast<std::uint64_t>(timeout.count()));
  } catch (GenICam::TimeoutException &) {
    return false;
  } catch (GenICam::GenericException & exception) {
    throw sdk_error("fetch a frame", exception);
  }

  try {
    const bool complete = !frame->IsIncomplete();
    if (complete) {
      const std::size_t bytes_per_pixel = frame->GetBitsPerPixel() / 8;
      image.width = static_cast<std::uint32_t>(frame->GetWidth());
      image.height = static_cast<std::uint32_t>(frame->GetHeight());
      image.encoding = handles_->ros_encoding;
      image.is_bigendian = 0;
      image.step = static_cast<std::uint32_t>(image.width * bytes_per_pixel);

      // assign() copies the pixels in one pass. resize() followed by memcpy would first zero
      // the whole buffer, which is a second pass over several megabytes per frame.
      const std::uint8_t * pixels = frame->GetData();
      image.data.assign(pixels, pixels + static_cast<std::size_t>(image.step) * image.height);
    }
    handles_->device->RequeueBuffer(frame);
    return complete;
  } catch (GenICam::GenericException & exception) {
    throw sdk_error("read a frame", exception);
  }
}

}  // namespace cortex_lucid_camera::camera_driver
