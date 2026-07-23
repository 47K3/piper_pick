cmake_minimum_required(VERSION 3.8)
project(piper_pick_demo)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

find_package(controller_manager_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(
  pick_by_xyz
  src/pick_by_xyz.cpp
)

ament_target_dependencies(
  pick_by_xyz
  rclcpp
  controller_manager_msgs
  std_msgs
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  tf2
  tf2_geometry_msgs
)

install(
  TARGETS pick_by_xyz
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config models launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(
  PROGRAMS scripts/reset_takeaway_bag.sh
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_go2_scene_assets
    test/test_go2_scene_assets.py
  )
endif()

ament_package()
