#ifndef CORTEX_UTILS__PARAMETERS_HPP_
#define CORTEX_UTILS__PARAMETERS_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cortex_utils
{
/// Inclusive bounds for a numeric parameter. ROS rejects any attempt to set a value outside them.
struct ParameterRange
{
  double minimum;
  double maximum;
};

/**
 * @brief Declares one node parameter with a description and optional bounds.
 *
 * The description and bounds show up in `ros2 param describe` and in the Foxglove parameter
 * panel, so write the description for the person tuning the car at the track.
 *
 * @return The parameter value after overrides from the parameter file or command line.
 */
template <class ValueT>
ValueT declare_parameter(
  rclcpp::Node & node, const std::string & name, const ValueT & default_value,
  const std::string & description, const std::optional<ParameterRange> & range = std::nullopt)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;

  if (range) {
    if constexpr (std::is_floating_point_v<ValueT>) {
      rcl_interfaces::msg::FloatingPointRange floating_point_range;
      floating_point_range.from_value = range->minimum;
      floating_point_range.to_value = range->maximum;
      descriptor.floating_point_range.push_back(floating_point_range);
    } else if constexpr (std::is_integral_v<ValueT> && !std::is_same_v<ValueT, bool>) {
      rcl_interfaces::msg::IntegerRange integer_range;
      integer_range.from_value = static_cast<std::int64_t>(range->minimum);
      integer_range.to_value = static_cast<std::int64_t>(range->maximum);
      descriptor.integer_range.push_back(integer_range);
    }
  }

  return node.declare_parameter<ValueT>(name, default_value, descriptor);
}

/// Overload so string parameters can be declared with a string literal default.
inline std::string declare_parameter(
  rclcpp::Node & node, const std::string & name, const char * default_value,
  const std::string & description)
{
  return declare_parameter<std::string>(node, name, std::string{default_value}, description);
}

/**
 * @brief Calls a function shortly after any parameter of the node has been changed at runtime.
 *
 * A node keeps one of these next to its Parameters object so that `ros2 param set` and the
 * Foxglove parameter panel take effect without a restart:
 *
 *   parameter_refresh_{*node_, [this]() { parameters_.update_parameters(); }}
 *
 * ROS reports a change before the new value is stored, so the refresh is deferred to a one-shot
 * timer. The timer runs on the node's own executor thread, which means the function never races
 * with the node's message callbacks.
 */
class ParameterRefresh
{
public:
  ParameterRefresh(rclcpp::Node & node, std::function<void()> on_parameters_changed)
  : on_parameters_changed_{std::move(on_parameters_changed)},
    refresh_timer_{node.create_wall_timer(
      std::chrono::nanoseconds{0},
      [this]() {
        refresh_timer_->cancel();
        on_parameters_changed_();
      })},
    set_parameters_callback_{
      node.add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &) {
        refresh_timer_->reset();
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        return result;
      })}
  {
    refresh_timer_->cancel();
  }

  ParameterRefresh(const ParameterRefresh &) = delete;
  ParameterRefresh & operator=(const ParameterRefresh &) = delete;

private:
  std::function<void()> on_parameters_changed_;
  std::shared_ptr<rclcpp::TimerBase> refresh_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr set_parameters_callback_;
};

}  // namespace cortex_utils

#endif  // CORTEX_UTILS__PARAMETERS_HPP_
