"""Validate active ArUco search and stable target latching in Gazebo."""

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
    default_config_path = os.path.join(
        demo_share, 'config', 'active_observation_sim.yaml'
    )
    config_path = LaunchConfiguration('config_file')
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
                'allow_trajectory_execution': True,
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
    handle_pose = Node(
        package='piper_pick_demo',
        executable='aruco_handle_pose_node.py',
        name='aruco_handle_pose',
        output='screen',
        parameters=[config_path],
    )
    camera_collision = Node(
        package='piper',
        executable='piper_camera_collision_model',
        name='piper_camera_collision_model',
        output='screen',
        parameters=[config_path],
    )
    observer = Node(
        package='piper_pick_demo',
        executable='active_observation',
        name='piper_active_observation',
        output='screen',
        parameters=[config_path],
    )
    fixture = Node(
        package='piper_pick_demo',
        executable='sim_active_observation_fixture.py',
        name='sim_active_observation_fixture',
        output='screen',
        parameters=[config_path, {
            'marker_offset_x': ParameterValue(
                LaunchConfiguration('marker_offset_x'),
                value_type=float,
            ),
            'marker_offset_y': ParameterValue(
                LaunchConfiguration('marker_offset_y'),
                value_type=float,
            ),
            'randomize_marker_pose': ParameterValue(
                LaunchConfiguration('randomize_marker_pose'),
                value_type=bool,
            ),
            'random_seed': ParameterValue(
                LaunchConfiguration('random_seed'),
                value_type=int,
            ),
            'random_trial_index': ParameterValue(
                LaunchConfiguration('random_trial_index'),
                value_type=int,
            ),
        }],
    )
    validator = Node(
        package='piper_pick_demo',
        executable='aruco_plan_validator',
        name='aruco_plan_validator',
        output='screen',
        parameters=[config_path],
    )
    monitor = Node(
        package='piper_pick_demo',
        executable='sim_aruco_validation_monitor.py',
        name='sim_aruco_validation_monitor',
        output='screen',
        parameters=[config_path],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument(
            'config_file', default_value=default_config_path
        ),
        DeclareLaunchArgument('marker_offset_x', default_value='0.14'),
        DeclareLaunchArgument('marker_offset_y', default_value='0.0'),
        DeclareLaunchArgument(
            'randomize_marker_pose', default_value='false'
        ),
        DeclareLaunchArgument('random_seed', default_value='20260806'),
        DeclareLaunchArgument('random_trial_index', default_value='0'),
        LogInfo(msg=(
            'GAZEBO ACTIVE OBSERVATION: the fixture moves to a reference '
            'view, spawns a configured marker, returns to safe_park, then '
            'runs the active-observation scan. Optional random positions are '
            'seeded and reproducible. The final plan is plan-only.'
        )),
        gazebo,
        TimerAction(period=3.0, actions=[
            move_group,
            detector,
            handle_pose,
            monitor,
        ]),
        TimerAction(period=4.0, actions=[rviz]),
        TimerAction(period=5.0, actions=[camera_collision, observer]),
        TimerAction(period=7.0, actions=[fixture, validator]),
    ])
