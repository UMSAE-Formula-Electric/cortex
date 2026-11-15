#ifndef VEHICLE_BRINGUP_NODE_THREADS_HPP
#define VEHICLE_BRINGUP_NODE_THREADS_HPP

#include <pthread.h>

#include <atomic>
#include <exception>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace vehicle_bringup
{
/**
 * @brief Owns a set of nodes and runs each one on its own thread inside this process.
 *
 * One thread per node means:
 *   - a node's callbacks never run concurrently with each other, so node code needs no locks;
 *   - a slow callback in one node (cone detection) cannot delay another node (the controller);
 *   - the nodes spread across the CPU cores of the Jetson.
 *
 * Usage: add() every node, then start(), then wait().
 */
class NodeThreads
{
public:
  NodeThreads() = default;
  NodeThreads(const NodeThreads &) = delete;
  NodeThreads & operator=(const NodeThreads &) = delete;

  ~NodeThreads()
  {
    wait();
  }

  /**
   * @brief Constructs a node and keeps it alive until this object is destroyed.
   *
   * @tparam NodeT  A cortex node wrapper class, for example cortex_control::mpc::MpcNode.
   */
  template <class NodeT>
  void add(const rclcpp::NodeOptions & options)
  {
    auto node = std::make_shared<NodeT>(options);
    node_base_interfaces_.push_back(node->get_node_base_interface());
    nodes_.push_back(std::move(node));
  }

  /// Starts spinning every node. Called once, after all nodes have been added, so that every
  /// publisher and subscription exists before the first message flows.
  void start()
  {
    for (const auto & node_base_interface : node_base_interfaces_) {
      threads_.emplace_back([this, node_base_interface]() { spin(node_base_interface); });
    }
  }

  /// Blocks until ROS shuts down (Ctrl-C) or a node fails.
  void wait()
  {
    for (std::thread & thread : threads_) {
      if (thread.joinable()) {
        thread.join();
      }
    }
  }

  /// @return true if any node stopped because of an unhandled exception.
  bool failed() const
  {
    return failed_;
  }

private:
  void spin(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_base_interface)
  {
    // Shows up in top -H and in debuggers. Linux limits thread names to 15 characters.
    std::string thread_name = std::string{node_base_interface->get_name()}.substr(0, 15);
    pthread_setname_np(pthread_self(), thread_name.c_str());

    try {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node_base_interface);
      executor.spin();
    } catch (const std::exception & exception) {
      // A pipeline with a dead stage must not keep driving: stop every node so the process
      // exits and the vehicle-side watchdogs see the commands stop.
      RCLCPP_FATAL(
        rclcpp::get_logger(node_base_interface->get_name()),
        "Unhandled exception, shutting the pipeline down: %s", exception.what());
      failed_ = true;
      rclcpp::shutdown();
    }
  }

  std::vector<std::shared_ptr<void>> nodes_;
  std::vector<rclcpp::node_interfaces::NodeBaseInterface::SharedPtr> node_base_interfaces_;
  std::vector<std::thread> threads_;
  std::atomic<bool> failed_{false};
};

}  // namespace vehicle_bringup

#endif  // VEHICLE_BRINGUP_NODE_THREADS_HPP
