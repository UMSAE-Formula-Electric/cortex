cmake_minimum_required(VERSION 3.16)
project(cortex_mapping)

find_package(ament_cmake REQUIRED)
find_package(cortex_interfaces REQUIRED)
find_package(cortex_utils REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

cortex_package_defaults()

set(dependencies
  cortex_interfaces
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

cortex_add_node(initial_pose_guess
  SOURCES
    src/initial_pose_guess/initial_pose_guess_node.cpp
    src/initial_pose_guess/parameters.cpp
  DEPENDENCIES ${dependencies})

cortex_add_node(slam
  SOURCES
    src/slam/parameters.cpp
    src/slam/slam_node.cpp
  DEPENDENCIES ${dependencies})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_initial_pose_guess_node.cpp
    test/test_slam_node.cpp)
  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}_initial_pose_guess
    ${PROJECT_NAME}_slam)
endif()

cortex_finish_package(${dependencies})
