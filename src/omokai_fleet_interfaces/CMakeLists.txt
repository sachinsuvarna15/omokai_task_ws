cmake_minimum_required(VERSION 3.8)
project(omokai_fleet_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FleetAgentState.msg"
  "msg/FleetState.msg"
  "msg/ResourceState.msg"
  "srv/SetFleetMode.srv"
  "srv/ReportTargetFound.srv"
  "srv/RequestResource.srv"
  "srv/ReleaseResource.srv"
  "srv/StartColumn.srv"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
