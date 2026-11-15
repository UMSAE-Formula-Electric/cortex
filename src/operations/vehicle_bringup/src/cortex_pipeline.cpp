// The whole software pipeline diagram in one process.
//
// Read main() next to the diagram: every box on the diagram is one add<>() line below, in the
// order data flows through the car. The arrows between the boxes are the topics listed in
// cortex_utils/topics.hpp.
//
//   ros2 run vehicle_bringup cortex_pipeline [--no-camera] [--no-lidar] --ros-args --params-file ...
//
// Normally started through `ros2 launch vehicle_bringup pipeline.launch.py`.

#include <algorithm>
#include <exception>
#include <string>
#include <vector>

#include "cortex_control/mpc/mpc_node.hpp"
#include "cortex_lucid_camera/camera_driver/camera_driver_node.hpp"
#include "cortex_mapping/initial_pose_guess/initial_pose_guess_node.hpp"
#include "cortex_mapping/slam/slam_node.hpp"
#include "cortex_mcu_interface/odometry/odometry_node.hpp"
#include "cortex_mcu_interface/steer_control/steer_control_node.hpp"
#include "cortex_mcu_interface/throttle_control/throttle_control_node.hpp"
#include "cortex_perception/sensor_fusion/sensor_fusion_node.hpp"
#include "cortex_planning/global_path/global_path_node.hpp"
#include "cortex_planning/local_path/local_path_node.hpp"
#include "cortex_rslidar/rslidar_driver/rslidar_driver_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vehicle_bringup/node_threads.hpp"

namespace
{
constexpr char kNoCameraFlag[] = "--no-camera";
constexpr char kNoLidarFlag[] = "--no-lidar";

bool has_flag(const std::vector<std::string> & arguments, const std::string & flag)
{
  return std::find(arguments.begin(), arguments.end(), flag) != arguments.end();
}
}  // namespace

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::Logger logger = rclcpp::get_logger("cortex_pipeline");
  std::vector<std::string> arguments = rclcpp::remove_ros_arguments(argc, argv);

  // Intra-process communication hands a published message to the subscribers in this process
  // as a pointer. An image or point cloud is never copied or serialized on its way from the
  // driver to perception.
  rclcpp::NodeOptions options = rclcpp::NodeOptions().use_intra_process_comms(true);

  vehicle_bringup::NodeThreads pipeline;
  try {
    // camera_ws and lidar_ws: skipped when replaying a recording or running against a simulator.
    if (!has_flag(arguments, kNoCameraFlag)) {
      pipeline.add<cortex_lucid_camera::camera_driver::CameraDriverNode>(options);
    }
    if (!has_flag(arguments, kNoLidarFlag)) {
      pipeline.add<cortex_rslidar::rslidar_driver::RslidarDriverNode>(options);
    }

    // MCU Interface, sensor side
    pipeline.add<cortex_mcu_interface::odometry::OdometryNode>(options);

    // perception_ws
    pipeline.add<cortex_perception::sensor_fusion::SensorFusionNode>(options);

    // slam_ws
    pipeline.add<cortex_mapping::initial_pose_guess::InitialPoseGuessNode>(options);
    pipeline.add<cortex_mapping::slam::SlamNode>(options);

    // pnc_ws
    pipeline.add<cortex_planning::global_path::GlobalPathNode>(options);
    pipeline.add<cortex_planning::local_path::LocalPathNode>(options);
    pipeline.add<cortex_control::mpc::MpcNode>(options);

    // MCU Interface, actuator side
    pipeline.add<cortex_mcu_interface::throttle_control::ThrottleControlNode>(options);
    pipeline.add<cortex_mcu_interface::steer_control::SteerControlNode>(options);
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(logger, "Could not construct the pipeline: %s", exception.what());
    rclcpp::shutdown();
    return 1;
  }

  pipeline.start();
  RCLCPP_INFO(logger, "Pipeline running.");
  pipeline.wait();

  rclcpp::shutdown();
  return pipeline.failed() ? 1 : 0;
}
