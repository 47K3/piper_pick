cmake_minimum_required(VERSION 3.8)
project(piper_pick_demo)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)

find_package(control_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(piper_msgs REQUIRED)

find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(
  pick_by_xyz
  src/pick_by_xyz.cpp
)

add_executable(
  aruco_plan_validator
  src/aruco_plan_validator.cpp
)

add_executable(
  active_observation
  src/active_observation.cpp
)

add_executable(
  startup_safe_park
  src/startup_safe_park.cpp
)

add_library(
  stable_grasp_plugin SHARED
  src/stable_grasp_plugin.cpp
)

target_include_directories(
  stable_grasp_plugin PRIVATE
  ${GAZEBO_INCLUDE_DIRS}
)

target_link_libraries(
  stable_grasp_plugin
  ${GAZEBO_LIBRARIES}
)

ament_target_dependencies(
  stable_grasp_plugin
  rclcpp
  gazebo_ros
  std_srvs
)

ament_target_dependencies(
  pick_by_xyz
  rclcpp
  rclcpp_action
  control_msgs
  controller_manager_msgs
  trajectory_msgs
  std_msgs
  geometry_msgs
  std_srvs
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  tf2
  tf2_geometry_msgs
)

ament_target_dependencies(
  aruco_plan_validator
  rclcpp
  std_msgs
  geometry_msgs
  moveit_ros_planning_interface
)

ament_target_dependencies(
  active_observation
  rclcpp
  std_msgs
  geometry_msgs
  std_srvs
  moveit_ros_planning_interface
  moveit_msgs
)

ament_target_dependencies(
  startup_safe_park
  rclcpp
  std_msgs
  std_srvs
  piper_msgs
  moveit_ros_planning_interface
)

install(
  TARGETS
    pick_by_xyz
    aruco_plan_validator
    active_observation
    startup_safe_park
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS stable_grasp_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY config models launch worlds
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

# Reuse aruco_ros's tested marker image in the Gazebo model resource tree.
# The SDF remains the existing dynamic takeaway-bag model; only its visual
# surface receives this texture.
install(
  FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/../aruco_ros/aruco_ros/etc/marker582_5cm_margin_2cm.jpg
  DESTINATION
    share/${PROJECT_NAME}/models/aruco_marker_582/materials/textures
)

install(
  FILES
    REAL_HARDWARE.md
    REAL_HARDWARE_ZH.md
    GO2W_TAKEAWAY_INTEGRATION_ZH.md
    HANDLE_PICK_PIPELINE_ZH.md
    ARUCO_PLAN_SIM_ZH.md
    ${CMAKE_CURRENT_SOURCE_DIR}/../../D435_ARUCO_HANDLE_PICK_ZH.md
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/reset_takeaway_bag.sh
    scripts/aruco_bag_pose_node.py
    scripts/aruco_handle_pose_node.py
    scripts/aruco_platform_pose_node.py
    scripts/takeaway_pick_input_node.py
    scripts/go2w_takeaway_gateway.py
    scripts/sim_aruco_marker_spawner.py
    scripts/sim_takeaway_bag_marker_spawner.py
    scripts/sim_aruco_validation_monitor.py
    scripts/sim_active_observation_fixture.py
    scripts/sim_active_observation_starter.py
    scripts/sim_random_scene_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_go2_scene_assets
    test/test_go2_scene_assets.py
  )
  ament_add_pytest_test(
    test_real_hardware_assets
    test/test_real_hardware_assets.py
  )
  ament_add_pytest_test(
    test_aruco_follow_assets
    test/test_aruco_follow_assets.py
  )
  ament_add_pytest_test(
    test_takeaway_perception_pipeline
    test/test_takeaway_perception_pipeline.py
  )
  ament_add_pytest_test(
    test_aruco_plan_sim_assets
    test/test_aruco_plan_sim_assets.py
  )
endif()

ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo_plugin_path.dsv.in"
)

ament_package()
