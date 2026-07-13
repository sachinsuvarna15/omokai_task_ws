cmake_minimum_required(VERSION 3.8)
project(omokai_gz_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(gz-math7 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

# ============================================================
# Actor controller plugin
# ============================================================

add_library(omokai_actor_controller_system SHARED
  src/actor_controller_system.cpp
)

target_link_libraries(omokai_actor_controller_system
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-math7::gz-math7
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

# ============================================================
# Human proxy controller plugin
# ============================================================

add_library(omokai_human_proxy_controller SHARED
  src/human_proxy_controller_system.cpp
)

target_link_libraries(omokai_human_proxy_controller
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-math7::gz-math7
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

# ============================================================
# Animated actor pose publisher
# ============================================================

add_library(omokai_actor_pose_publisher_system SHARED
  src/actor_pose_publisher_system.cpp
)

target_link_libraries(omokai_actor_pose_publisher_system
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-math7::gz-math7
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

# ============================================================
# Bookstore tracked-object pose publisher
# ============================================================

add_library(omokai_bookstore_object_pose_publisher_system SHARED
  src/bookstore_object_pose_publisher_system.cpp
)

target_link_libraries(omokai_bookstore_object_pose_publisher_system
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-math7::gz-math7
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

# ============================================================
# Human collision proxy system
# ============================================================

add_library(omokai_human_collision_proxy_system SHARED
  src/human_collision_proxy_system.cpp
)

target_link_libraries(omokai_human_collision_proxy_system
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
)

# ============================================================
# Robot pose guard system
# ============================================================

add_library(omokai_robot_pose_guard_system SHARED
  src/robot_pose_guard_system.cpp
)

target_link_libraries(omokai_robot_pose_guard_system
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
)

# ============================================================
# World pose lock system
# ============================================================

add_library(omokai_world_pose_lock_system SHARED
  src/world_pose_lock_system.cpp
)

target_link_libraries(omokai_world_pose_lock_system
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
)

# ============================================================
# Install all Gazebo system plugins
# ============================================================

install(
  TARGETS
    omokai_actor_controller_system
    omokai_human_proxy_controller
    omokai_actor_pose_publisher_system
    omokai_bookstore_object_pose_publisher_system
    omokai_human_collision_proxy_system
    omokai_robot_pose_guard_system
    omokai_world_pose_lock_system
  LIBRARY DESTINATION lib
)

# ==========================================================
# ROBOT GROUND TRUTH POSE PUBLISHER SYSTEM
# ==========================================================

add_library(
  RobotGroundTruthPosePublisherSystem
  SHARED
  src/robot_ground_truth_pose_publisher_system.cpp
)

target_link_libraries(
  RobotGroundTruthPosePublisherSystem
  PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-transport13::gz-transport13
)

install(
  TARGETS
  RobotGroundTruthPosePublisherSystem
  DESTINATION lib
)
ament_package()
