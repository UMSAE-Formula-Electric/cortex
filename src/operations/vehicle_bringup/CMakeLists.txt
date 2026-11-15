cmake_minimum_required(VERSION 3.16)
project(vehicle_bringup)

find_package(ament_cmake REQUIRED)
find_package(cortex_control REQUIRED)
find_package(cortex_lucid_camera REQUIRED)
find_package(cortex_mapping REQUIRED)
find_package(cortex_mcu_interface REQUIRED)
find_package(cortex_perception REQUIRED)
find_package(cortex_planning REQUIRED)
find_package(cortex_rslidar REQUIRED)
find_package(cortex_utils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)

cortex_package_defaults()

# Every node in the stack is a shared library. cortex_pipeline links them all and runs them in
# one process so that messages between them are passed by pointer instead of being serialized.
add_executable(cortex_pipeline src/cortex_pipeline.cpp)
target_include_directories(cortex_pipeline PRIVATE include)
target_link_libraries(cortex_pipeline
  cortex_control::cortex_control_mpc
  cortex_lucid_camera::cortex_lucid_camera_camera_driver
  cortex_mapping::cortex_mapping_initial_pose_guess
  cortex_mapping::cortex_mapping_slam
  cortex_mcu_interface::cortex_mcu_interface_odometry
  cortex_mcu_interface::cortex_mcu_interface_steer_control
  cortex_mcu_interface::cortex_mcu_interface_throttle_control
  cortex_perception::cortex_perception_sensor_fusion
  cortex_planning::cortex_planning_global_path
  cortex_planning::cortex_planning_local_path
  cortex_rslidar::cortex_rslidar_rslidar_driver
  Threads::Threads)

install(TARGETS cortex_pipeline RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
