cmake_minimum_required(VERSION 3.16)
project(cortex_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Cone.msg"
  "msg/ConeArray.msg"
  "msg/SteeringAngle.msg"
  "msg/SteeringCommand.msg"
  "msg/ThrottleCommand.msg"
  "msg/WheelSpeeds.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
