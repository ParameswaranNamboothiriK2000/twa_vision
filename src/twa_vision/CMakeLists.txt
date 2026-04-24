cmake_minimum_required(VERSION 3.8)
project(twa_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

# ── C++ MoveIt node ──────────────────────────────────────────
add_executable(moveit_controller src/moveit_controller.cpp)
ament_target_dependencies(moveit_controller
  rclcpp
  geometry_msgs
  std_msgs
  tf2_ros
  tf2_geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
)

install(TARGETS moveit_controller DESTINATION lib/${PROJECT_NAME})

# ── Python scripts ───────────────────────────────────────────
install(PROGRAMS
  scripts/vision_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# ── Launch / config ──────────────────────────────────────────
install(DIRECTORY launch config urdf
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
