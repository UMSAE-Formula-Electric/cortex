cmake_minimum_required(VERSION 3.16)
project(cortex_lucid_camera)

find_package(ament_cmake REQUIRED)
find_package(cortex_utils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

cortex_package_defaults()

set(dependencies
  rclcpp
  sensor_msgs
)

# The ArenaSDK is a vendor download. Without it the package still builds, with a camera device
# that reports "built without the ArenaSDK" at runtime, so laptops and CI can build the workspace.
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(ArenaSDK QUIET)
if(ArenaSDK_FOUND)
  message(STATUS "ArenaSDK found: ${ArenaSDK_INCLUDE_DIR}")
  set(arena_device_source src/camera_driver/arena_device.cpp)
  set(arena_device_libraries ArenaSDK::ArenaSDK)
else()
  message(WARNING
    "ArenaSDK not found. cortex_lucid_camera is being built WITHOUT camera support. Install the "
    "ArenaSDK or set ARENA_SDK_ROOT, then rebuild this package.")
  set(arena_device_source src/camera_driver/arena_device_unavailable.cpp)
  set(arena_device_libraries "")
endif()

cortex_add_node(camera_driver
  SOURCES
    ${arena_device_source}
    src/camera_driver/camera_driver_node.cpp
    src/camera_driver/parameters.cpp
  DEPENDENCIES ${dependencies}
  PRIVATE_LINK_LIBRARIES Threads::Threads ${arena_device_libraries})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME} test/test_camera_driver_node.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME}_camera_driver Threads::Threads)
endif()

cortex_finish_package(${dependencies})
