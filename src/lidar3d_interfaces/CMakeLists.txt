cmake_minimum_required(VERSION 3.8)
project(lidar3d_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
include(cmake/rosidl_adapter_utf8.cmake)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ScanFrame.msg"
  "msg/GroundPlane.msg"
  "msg/Detection.msg"
  "msg/DetectionArray.msg"
  "msg/RoadSurfaceGrid.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
