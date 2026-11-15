#ifndef CORTEX_LUCID_CAMERA_CAMERA_DRIVER_INTERNAL_CAMERA_DRIVER_NODE_HPP
#define CORTEX_LUCID_CAMERA_CAMERA_DRIVER_INTERNAL_CAMERA_DRIVER_NODE_HPP

#include <chrono>
#include <memory>
#include <stdexcept>
#include <stop_token>
#include <thread>
#include <utility>

#include "cortex_lucid_camera/camera_driver/parameters.hpp"
#include "cortex_utils/container.hpp"
#include "cortex_utils/qos.hpp"
#include "cortex_utils/stoppable_sleep.hpp"
#include "cortex_utils/topics.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace cortex_lucid_camera::camera_driver::internal
{
/**
 * @brief Implementation of the lucid_camera_driver node ("LUCID Driver / arena_sdk" on the
 * diagram).
 *
 * Reads        frames from a LUCID camera through the ArenaSDK
 * Publishes    /color/image_raw    sensor_msgs/Image
 *
 * The node has no subscriptions or timers. A dedicated thread waits for the next frame, copies
 * it once into an image message and publishes it. If the camera is missing or drops out, the
 * thread keeps retrying once a second, so the camera can be plugged in after the pipeline
 * starts.
 *
 * @tparam ContainerT  cortex_utils::Container on the car, TestContainer in unit tests.
 * @tparam DeviceT     ArenaDevice on the car, a fake camera in unit tests. Needs a constructor
 *                     taking DeviceSettings and a grab(image, timeout) method.
 */
template <class ContainerT, class DeviceT>
class CameraDriverNode
{
public:
  CameraDriverNode(ContainerT & container, const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("lucid_camera_driver", options)},
    parameters_{*node_},
    image_publisher_{container.template create_publisher<sensor_msgs::msg::Image>(
      *node_, cortex_utils::topics::kCameraImage, cortex_utils::qos::sensor_data())},
    capture_thread_{[this](const std::stop_token & stop_token) { capture_loop(stop_token); }}
  {
  }

  std::shared_ptr<rclcpp::Node> get_node()
  {
    return node_;
  }

private:
  static constexpr std::chrono::milliseconds kGrabTimeout{1000};
  static constexpr std::chrono::milliseconds kRetryInterval{1000};
  static constexpr int kWarningIntervalMs = 10000;

  void capture_loop(const std::stop_token & stop_token)
  {
    while (!stop_token.stop_requested() && rclcpp::ok()) {
      try {
        DeviceT device{parameters_.device_settings};
        RCLCPP_INFO(node_->get_logger(), "Camera opened, streaming.");
        publish_frames(device, stop_token);
      } catch (const std::runtime_error & error) {
        RCLCPP_ERROR_THROTTLE(
          node_->get_logger(), *node_->get_clock(), kWarningIntervalMs,
          "Camera unavailable, retrying every second: %s", error.what());
        cortex_utils::stoppable_sleep(stop_token, kRetryInterval);
      }
    }
  }

  void publish_frames(DeviceT & device, const std::stop_token & stop_token)
  {
    while (!stop_token.stop_requested() && rclcpp::ok()) {
      auto image = std::make_unique<sensor_msgs::msg::Image>();
      if (!device.grab(*image, kGrabTimeout)) {
        continue;
      }
      // TODO(perception): this is the arrival time on the Jetson. Switch to the camera's own
      // timestamp once the cameras are time-synced (PTP) for tighter fusion with the LiDAR.
      image->header.stamp = node_->now();
      image->header.frame_id = parameters_.frame_id;
      image_publisher_->publish(std::move(image));
    }
  }

  std::shared_ptr<rclcpp::Node> node_;
  Parameters parameters_;
  cortex_utils::PublisherOf<ContainerT, sensor_msgs::msg::Image> image_publisher_;

  // Declared last: it is the first member destroyed, which stops and joins the thread while
  // everything the thread uses is still alive.
  std::jthread capture_thread_;
};

}  // namespace cortex_lucid_camera::camera_driver::internal

#endif  // CORTEX_LUCID_CAMERA_CAMERA_DRIVER_INTERNAL_CAMERA_DRIVER_NODE_HPP
