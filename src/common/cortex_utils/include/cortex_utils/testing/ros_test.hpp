#ifndef CORTEX_UTILS__TESTING__ROS_TEST_HPP_
#define CORTEX_UTILS__TESTING__ROS_TEST_HPP_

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
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};
}  // namespace cortex_utils::testing

#endif  // CORTEX_UTILS__TESTING__ROS_TEST_HPP_
