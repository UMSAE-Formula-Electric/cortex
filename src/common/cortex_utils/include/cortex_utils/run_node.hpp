#ifndef CORTEX_UTILS__RUN_NODE_HPP_
#define CORTEX_UTILS__RUN_NODE_HPP_

#include "rclcpp/rclcpp.hpp"

namespace cortex_utils
{
/**
 * @brief Runs a single node in its own process. Used by each node's main.cpp.
 *
 * The car runs every node inside the composed cortex_pipeline process instead. Standalone
 * executables are for debugging one node at a time and are only built with
 * -DBUILD_NODE_EXECUTABLES=ON.
 *
 * @tparam NodeT  A cortex node wrapper class, for example cortex_control::mpc::MpcNode.
 */
template <class NodeT>
int run_node(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  {
    NodeT node{rclcpp::NodeOptions()};
    rclcpp::spin(node.get_node_base_interface());
  }
  rclcpp::shutdown();
  return 0;
}
}  // namespace cortex_utils

#endif  // CORTEX_UTILS__RUN_NODE_HPP_
