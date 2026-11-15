cmake_minimum_required(VERSION 3.16)
project(cortex_control)

find_package(ament_cmake REQUIRED)
find_package(cortex_interfaces REQUIRED)
find_package(cortex_utils REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

cortex_package_defaults()

set(dependencies
  cortex_interfaces
  nav_msgs
  rclcpp
  sensor_msgs
)

cortex_add_node(mpc
  SOURCES
    src/mpc/mpc_node.cpp
    src/mpc/parameters.cpp
  DEPENDENCIES ${dependencies})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME} test/test_mpc_node.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME}_mpc)
endif()

cortex_finish_package(${dependencies})
