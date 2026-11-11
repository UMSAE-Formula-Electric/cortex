cmake_minimum_required(VERSION 3.16)
project(cortex_planning)

find_package(ament_cmake REQUIRED)
find_package(cortex_interfaces REQUIRED)
find_package(cortex_utils REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

cortex_package_defaults()

set(dependencies
  cortex_interfaces
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
)

cortex_add_node(global_path
  SOURCES
    src/global_path/global_path_node.cpp
    src/global_path/parameters.cpp
  DEPENDENCIES ${dependencies})

cortex_add_node(local_path
  SOURCES
    src/local_path/local_path_node.cpp
    src/local_path/parameters.cpp
  DEPENDENCIES ${dependencies})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_global_path_node.cpp
    test/test_local_path_node.cpp)
  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}_global_path
    ${PROJECT_NAME}_local_path)
endif()

cortex_finish_package(${dependencies})
