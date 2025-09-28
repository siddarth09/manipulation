cmake_minimum_required(VERSION 3.8)
project(manipulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -------------------------------
# Dependencies
# -------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(Eigen3 REQUIRED)

# -------------------------------
# Executable
# -------------------------------
add_executable(move_group_tutorial src/move_group_tutorial.cpp)

ament_target_dependencies(move_group_tutorial
  rclcpp
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_visual_tools
  Eigen3
)

add_executable(robot_state_tutorial src/robots_state.cpp)

ament_target_dependencies(robot_state_tutorial
  rclcpp
  moveit_core
  Eigen3
  moveit_ros_planning 
)


add_executable(planning_scene_tutorial src/planning_scene_tutorial.cpp)

ament_target_dependencies(planning_scene_tutorial
  rclcpp
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_visual_tools
  Eigen3
)


# -------------------------------
# Installation
# -------------------------------
install(TARGETS 
  move_group_tutorial
  robot_state_tutorial
  planning_scene_tutorial
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)
# -------------------------------
# Testing (optional)
# -------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
