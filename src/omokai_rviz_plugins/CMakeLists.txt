cmake_minimum_required(VERSION 3.8)
project(omokai_rviz_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(omokai_fleet_interfaces REQUIRED)

find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)

find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(
  ${PROJECT_NAME}
  SHARED

  src/robot_selector_panel.cpp
  src/fleet_manager_panel.cpp
  src/multi_robot_nav2_goal_tool.cpp

  include/omokai_rviz_plugins/robot_selector_panel.hpp
  include/omokai_rviz_plugins/fleet_manager_panel.hpp
  include/omokai_rviz_plugins/multi_robot_nav2_goal_tool.hpp
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC

  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  ${PROJECT_NAME}

  pluginlib

  rclcpp
  rclcpp_action

  nav2_msgs
  geometry_msgs
  std_msgs
  std_srvs
  omokai_fleet_interfaces

  rviz_common
  rviz_default_plugins
)

target_link_libraries(
  ${PROJECT_NAME}
  Qt5::Widgets
)

pluginlib_export_plugin_description_file(
  rviz_common
  plugin_description.xml
)

install(
  TARGETS
  ${PROJECT_NAME}

  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(
  include
)

ament_export_libraries(
  ${PROJECT_NAME}
)

ament_export_dependencies(
  pluginlib
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
  std_msgs
  std_srvs
  omokai_fleet_interfaces
  rviz_common
  rviz_default_plugins
)

ament_package()

# OMOKAI_FLEET_RVIZ_NAV2_GOAL_V1_3
