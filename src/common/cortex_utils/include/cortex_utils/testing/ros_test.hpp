#ifndef CORTEX_UTILS_TESTING_ROS_TEST_HPP
#define CORTEX_UTILS_TESTING_ROS_TEST_HPP

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"

namespace cortex_utils::testing
{
/**
 * @brief GoogleTest fixture for tests that construct a node.
 *
 * Constructing a node needs an initialized ROS context for its parameters, clock and logger.
 * Nothing is spun, so tests stay fast and deterministic.
 */
class RosTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()  // NOLINT(readability-identifier-naming): name set by GoogleTest
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()  // NOLINT(readability-identifier-naming): name set by GoogleTest
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};
}  // namespace cortex_utils::testing

#endif  // CORTEX_UTILS_TESTING_ROS_TEST_HPP
