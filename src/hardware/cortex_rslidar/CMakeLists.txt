cmake_minimum_required(VERSION 3.16)
project(cortex_rslidar)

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

cortex_add_node(rslidar_driver
  SOURCES
    src/rslidar_driver/m1_cloud_assembler.cpp
    src/rslidar_driver/parameters.cpp
    src/rslidar_driver/rslidar_driver_node.cpp
    src/rslidar_driver/udp_receiver.cpp
  DEPENDENCIES ${dependencies}
  PRIVATE_LINK_LIBRARIES Threads::Threads)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_m1_cloud_assembler.cpp
    test/test_rslidar_driver_node.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME}_rslidar_driver Threads::Threads)
endif()

cortex_finish_package(${dependencies})
