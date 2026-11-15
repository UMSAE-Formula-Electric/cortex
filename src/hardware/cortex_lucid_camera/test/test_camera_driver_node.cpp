#include <atomic>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <thread>

#include "cortex_lucid_camera/camera_driver/internal/camera_driver_node.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "cortex_utils/testing/test_container.hpp"
#include "cortex_utils/topics.hpp"
#include "gtest/gtest.h"
#include "sensor_msgs/msg/image.hpp"

namespace cortex_lucid_camera::camera_driver
{
namespace
{
using cortex_utils::testing::TestContainer;

/// Stands in for ArenaDevice: a 4 by 2 camera that can be told to be unplugged at first.
class FakeDevice
{
public:
  explicit FakeDevice(const DeviceSettings & settings) : encoding_{settings.pixel_format}
  {
    if (open_attempts++ < failed_open_attempts) {
      throw std::runtime_error{"no camera connected"};
    }
  }

  bool grab(sensor_msgs::msg::Image & image, std::chrono::milliseconds)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds{2});
    image.width = 4;
    image.height = 2;
    image.encoding = encoding_;
    image.step = 4;
    image.data.assign(8, std::uint8_t{128});
    return true;
  }

  static inline std::atomic<int> open_attempts{0};
  static inline std::atomic<int> failed_open_attempts{0};

private:
  std::string encoding_;
};

class CameraDriverNodeTest : public cortex_utils::testing::RosTest
{
protected:
  void SetUp() override
  {
    FakeDevice::open_attempts = 0;
    FakeDevice::failed_open_attempts = 0;
  }

  /// @return The first image the node publishes, or nullptr if none arrives in time.
  static std::shared_ptr<const sensor_msgs::msg::Image> wait_for_image(
    const TestContainer & container, std::chrono::seconds timeout)
  {
    auto image_publisher =
      container.publisher<sensor_msgs::msg::Image>(cortex_utils::topics::kCameraImage);
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (image_publisher->message_count() == 0 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }
    return image_publisher->message_count() == 0 ? nullptr : image_publisher->messages().front();
  }

  static rclcpp::NodeOptions options()
  {
    return rclcpp::NodeOptions().parameter_overrides(
      {{"frame_id", "front_camera"}, {"pixel_format", "mono8"}});
  }
};

TEST_F(CameraDriverNodeTest, FramesArePublishedStampedAndTaggedWithTheConfiguredFrame)
{
  TestContainer container;
  internal::CameraDriverNode<TestContainer, FakeDevice> node{container, options()};

  auto image = wait_for_image(container, std::chrono::seconds{2});
  ASSERT_NE(image, nullptr) << "no image within 2 s";
  EXPECT_EQ(image->header.frame_id, "front_camera");
  EXPECT_GT(image->header.stamp.sec, 0);
  EXPECT_EQ(image->encoding, "mono8");
  EXPECT_EQ(image->width, 4u);
  EXPECT_EQ(image->data.size(), 8u);
}

TEST_F(CameraDriverNodeTest, KeepsRetryingUntilTheCameraAppears)
{
  FakeDevice::failed_open_attempts = 1;
  TestContainer container;
  internal::CameraDriverNode<TestContainer, FakeDevice> node{container, options()};

  auto image = wait_for_image(container, std::chrono::seconds{5});
  ASSERT_NE(image, nullptr) << "node did not recover after the camera appeared";
  EXPECT_GE(FakeDevice::open_attempts.load(), 2);
}

}  // namespace
}  // namespace cortex_lucid_camera::camera_driver
