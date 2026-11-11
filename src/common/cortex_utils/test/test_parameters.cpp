#include <chrono>
#include <memory>
#include <string>

#include "cortex_utils/parameters.hpp"
#include "cortex_utils/testing/ros_test.hpp"
#include "gtest/gtest.h"

namespace cortex_utils::testing
{
namespace
{
class ParametersTest : public RosTest
{
};

TEST_F(ParametersTest, DeclaredParameterReturnsDefaultAndCarriesDescription)
{
  rclcpp::Node node{"parameters_default"};

  const double gain = declare_parameter(node, "gain", 2.5, "Proportional gain.");
  const std::string frame = declare_parameter(node, "frame", "base_link", "Output frame.");

  EXPECT_DOUBLE_EQ(gain, 2.5);
  EXPECT_EQ(frame, "base_link");
  EXPECT_EQ(node.describe_parameter("gain").description, "Proportional gain.");
}

TEST_F(ParametersTest, OverrideReplacesDefault)
{
  rclcpp::Node node{
    "parameters_override", rclcpp::NodeOptions().parameter_overrides({{"horizon_steps", 40}})};

  EXPECT_EQ(declare_parameter(node, "horizon_steps", 20, "Prediction horizon."), 40);
}

TEST_F(ParametersTest, ValueOutsideRangeIsRejected)
{
  rclcpp::Node node{"parameters_range"};
  declare_parameter(node, "max_throttle", 0.2, "Throttle limit.", ParameterRange{0.0, 1.0});

  EXPECT_FALSE(node.set_parameter(rclcpp::Parameter{"max_throttle", 1.5}).successful);
  EXPECT_TRUE(node.set_parameter(rclcpp::Parameter{"max_throttle", 0.8}).successful);
}

TEST_F(ParametersTest, RefreshRunsAfterTheNewValueIsStored)
{
  auto node = std::make_shared<rclcpp::Node>("parameters_refresh");
  declare_parameter(*node, "gain", 1.0, "Proportional gain.");

  double refreshed_gain = 0.0;
  const ParameterRefresh parameter_refresh{
    *node, [&]() { refreshed_gain = node->get_parameter("gain").as_double(); }};

  node->set_parameter(rclcpp::Parameter{"gain", 3.0});
  EXPECT_DOUBLE_EQ(refreshed_gain, 0.0) << "refresh must wait for the executor";

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{2};
  while (refreshed_gain == 0.0 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds{10});
  }
  EXPECT_DOUBLE_EQ(refreshed_gain, 3.0);
}

}  // namespace
}  // namespace cortex_utils::testing
