cmake_minimum_required(VERSION 3.8)

project(omokai_gazebo_motion_lock)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(
  GZ_SIM
  REQUIRED
  IMPORTED_TARGET
  gz-sim8
)

pkg_check_modules(
  GZ_PLUGIN
  REQUIRED
  IMPORTED_TARGET
  gz-plugin2
)

pkg_check_modules(
  GZ_TRANSPORT
  REQUIRED
  IMPORTED_TARGET
  gz-transport13
)

pkg_check_modules(
  GZ_MSGS
  REQUIRED
  IMPORTED_TARGET
  gz-msgs10
)

add_library(
  omokai_gazebo_motion_lock_system
  SHARED
  src/motion_lock_system.cpp
)

target_compile_options(
  omokai_gazebo_motion_lock_system
  PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

target_link_libraries(
  omokai_gazebo_motion_lock_system
  PRIVATE
  PkgConfig::GZ_SIM
  PkgConfig::GZ_PLUGIN
  PkgConfig::GZ_TRANSPORT
  PkgConfig::GZ_MSGS
)

install(
  TARGETS
  omokai_gazebo_motion_lock_system
  LIBRARY DESTINATION lib
)

ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_sim_system_plugin_path.sh.in"
  "${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_sim_system_plugin_path.dsv.in"
)

ament_package()
