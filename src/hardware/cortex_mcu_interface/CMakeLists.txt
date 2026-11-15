cmake_minimum_required(VERSION 3.16)
project(cortex_mcu_interface)

find_package(ament_cmake REQUIRED)
find_package(can_msgs REQUIRED)
find_package(cortex_interfaces REQUIRED)
find_package(cortex_utils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

cortex_package_defaults()

set(dependencies
  can_msgs
  cortex_interfaces
  rclcpp
  sensor_msgs
)

cortex_add_node(odometry
  SOURCES
    src/odometry/odometry_node.cpp
    src/odometry/parameters.cpp
  DEPENDENCIES ${dependencies})

cortex_add_node(throttle_control
  SOURCES
    src/throttle_control/parameters.cpp
    src/throttle_control/throttle_control_node.cpp
  DEPENDENCIES ${dependencies})

cortex_add_node(steer_control
  SOURCES
    src/steer_control/parameters.cpp
    src/steer_control/steer_control_node.cpp
  DEPENDENCIES ${dependencies})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_can_protocol.cpp
    test/test_odometry_node.cpp
    test/test_steer_control_node.cpp
    test/test_throttle_control_node.cpp)
  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}_odometry
    ${PROJECT_NAME}_steer_control
    ${PROJECT_NAME}_throttle_control)
endif()

cortex_finish_package(${dependencies})
