cmake_minimum_required(VERSION 3.8)
project(pick_cube_real)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(pick_cube_real_node src/pick_cube_real_node.cpp)
ament_target_dependencies(
  pick_cube_real_node
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  std_srvs
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS pick_cube_real_node DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
install(FILES README_ZH.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_config.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_pick_cube_real_assets test/test_assets.py)
endif()

ament_package()
