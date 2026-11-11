cmake_minimum_required(VERSION 3.16)
project(cortex_utils)

include(cmake/cortex_package.cmake)
cortex_package_defaults()

find_package(ament_cmake REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(${PROJECT_NAME} INTERFACE rcl_interfaces rclcpp)

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(std_msgs REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_parameters.cpp
    test/test_test_container.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
  ament_target_dependencies(test_${PROJECT_NAME} std_msgs)
endif()

ament_export_targets(${PROJECT_NAME}Targets)
ament_export_dependencies(rcl_interfaces rclcpp)

# CONFIG_EXTRAS makes the cortex_* CMake helpers available to every package that calls
# find_package(cortex_utils).
ament_package(CONFIG_EXTRAS cmake/cortex_package.cmake)
