cmake_minimum_required(VERSION 3.16)
project(uav_nav_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/FollowerReport.msg
  msg/MissionStatus.msg
  msg/PlanReport.msg
  msg/RouteRequest.msg
  msg/SafetyReport.msg
  msg/WaypointReport.msg
  DEPENDENCIES std_msgs geometry_msgs nav_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
