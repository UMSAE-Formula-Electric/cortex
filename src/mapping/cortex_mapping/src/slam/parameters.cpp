#include "cortex_mapping/slam/parameters.hpp"

#include "cortex_utils/parameters.hpp"

namespace cortex_mapping::slam
{
namespace
{
constexpr char kLocalMapRangeName[] = "local_map_range_m";
constexpr char kAssociationDistanceName[] = "association_distance_m";
}  // namespace

Parameters::Parameters(rclcpp::Node & node) : node_{node}
{
  declare_parameters();
  update_parameters();
}

void Parameters::declare_parameters()
{
  cortex_utils::declare_parameter(
    node_, kLocalMapRangeName, 15.0,
    "Cones within this distance of the car are included in the local map [m].",
    cortex_utils::ParameterRange{1.0, 100.0});

  cortex_utils::declare_parameter(
    node_, kAssociationDistanceName, 0.5,
    "An observed cone closer than this to a mapped cone is treated as the same cone [m].",
    cortex_utils::ParameterRange{0.05, 5.0});
}

void Parameters::update_parameters()
{
  node_.get_parameter(kLocalMapRangeName, local_map_range_m);
  node_.get_parameter(kAssociationDistanceName, association_distance_m);
}

}  // namespace cortex_mapping::slam
