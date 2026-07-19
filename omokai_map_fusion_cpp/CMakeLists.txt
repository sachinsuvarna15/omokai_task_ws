cmake_minimum_required(VERSION 3.8)
project(omokai_map_fusion_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(
  replaceable_layer_fuser
  src/replaceable_layer_fuser.cpp
)

ament_target_dependencies(
  replaceable_layer_fuser
  builtin_interfaces
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
  std_srvs
  tf2
  tf2_ros
)

target_compile_options(
  replaceable_layer_fuser
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

install(
  TARGETS replaceable_layer_fuser
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
