cmake_minimum_required(VERSION 3.8)
project(omokai_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ==================================================
# DEPENDENCIES
# ==================================================

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# ==================================================
# CUSTOM ROS 2 INTERFACES
# ==================================================

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/DockAgent.action"
  
  "action/StayAgent.action"
  
  "srv/AcquireNavigationOwnership.srv"
  
  "srv/ReleaseNavigationOwnership.srv"
)

# ==================================================
# EXPORT RUNTIME DEPENDENCIES
# ==================================================

ament_export_dependencies(
  rosidl_default_runtime
)

# ==================================================
# TESTING
# ==================================================

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()

# ==================================================
# PACKAGE
# ==================================================

ament_package()
