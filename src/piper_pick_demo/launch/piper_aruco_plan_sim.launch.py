"""Run an isolated D435 -> ArUco -> MoveIt plan/execute experiment."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    demo_share = get_package_share_directory('piper_pick_demo')
    gazebo_share = get_package_share_directory('piper_gazebo')
    moveit_share = get_package_share_directory(
        'piper_with_gripper_moveit'
    )
    config_path = os.path.join(
        demo_share, 'config', 'aruco_plan_sim.yaml'
    )
    collision_config_path = os.path.join(
        demo_share, 'config', 'aruco_follow.yaml'
    )
    moveit_config = (
        MoveItConfigsBuilder(
            'piper', package_name='piper_with_gripper_moveit'
        )
        .to_moveit_configs()
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_share,
                'launch/piper_with_gripper/piper_gazebo.launch.py',
            )
        ),
        launch_arguments={
            'robot_x': '0.0',
            'robot_y': '0.0',
            'robot_z': '0.0',
            'robot_yaw': '0.0',
            'use_gui': LaunchConfiguration('use_gui'),
        }.items(),
    )

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {
                'use_sim_time': True,
                'allow_trajectory_execution': ParameterValue(
                    LaunchConfiguration('execute_trajectory'),
                    value_type=bool,
                ),
                'publish_robot_description_semantic': True,
                'publish_planning_scene': True,
                'publish_geometry_updates': True,
                'publish_state_updates': True,
                'publish_transforms_updates': True,
            },
        ],
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_share, 'launch/moveit_rviz.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    detector = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'image_is_rectified': True,
            'marker_size': 0.05,
            'marker_id': 582,
            'reference_frame': 'camera_color_optical_frame',
            'camera_frame': 'camera_color_optical_frame',
            'marker_frame': 'aruco_marker_582_detected',
        }],
        remappings=[
            ('/camera_info', '/camera/camera/color/camera_info'),
            ('/image', '/camera/camera/color/image_raw'),
        ],
    )

    pose_exporter = Node(
        package='piper_pick_demo',
        executable='aruco_bag_pose_node.py',
        name='aruco_bag_pose',
        output='screen',
        parameters=[config_path],
    )
    marker_spawner = Node(
        package='piper_pick_demo',
        executable='sim_aruco_marker_spawner.py',
        name='sim_aruco_marker_spawner',
        output='screen',
        parameters=[config_path, {
            'camera_distance': ParameterValue(
                LaunchConfiguration('camera_distance'), value_type=float
            ),
        }],
    )
    camera_collision = Node(
        package='piper',
        executable='piper_camera_collision_model',
        name='piper_camera_collision_model',
        output='screen',
        parameters=[collision_config_path],
    )
    validator = Node(
        package='piper_pick_demo',
        executable='aruco_plan_validator',
        name='aruco_plan_validator',
        output='screen',
        parameters=[config_path, {
            'marker_standoff': ParameterValue(
                LaunchConfiguration('marker_standoff'), value_type=float
            ),
            'execute_trajectory': ParameterValue(
                LaunchConfiguration('execute_trajectory'), value_type=bool
            ),
        }],
    )
    monitor = Node(
        package='piper_pick_demo',
        executable='sim_aruco_validation_monitor.py',
        name='sim_aruco_validation_monitor',
        output='screen',
        parameters=[config_path, {
            'expect_motion_execution': ParameterValue(
                LaunchConfiguration('execute_trajectory'), value_type=bool
            ),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('camera_distance', default_value='0.36'),
        DeclareLaunchArgument('marker_standoff', default_value='0.18'),
        DeclareLaunchArgument(
            'execute_trajectory', default_value='false'
        ),
        LogInfo(msg=(
            'SIMULATION ONLY: D435 renders ArUco 582, perception estimates '
            'its pose, and MoveIt plans or executes according to '
            'execute_trajectory.'
        )),
        gazebo,
        TimerAction(period=3.0, actions=[
            move_group,
            detector,
            pose_exporter,
            monitor,
        ]),
        TimerAction(period=6.0, actions=[camera_collision]),
        TimerAction(period=7.0, actions=[marker_spawner]),
        TimerAction(period=9.0, actions=[validator]),
        TimerAction(period=4.0, actions=[rviz]),
    ])
