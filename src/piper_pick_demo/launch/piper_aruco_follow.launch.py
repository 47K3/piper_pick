"""
Start locked eye-in-hand ArUco tracking on an existing real PiPER stack.

Prerequisite: piper_real_system.launch.py, D435, and aruco_single are already
running.  This launch never enables the vendor driver or starts Servo motion.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.actions import TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def _load_yaml(path):
    with open(path, 'r', encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def generate_launch_description():
    package_share = get_package_share_directory('piper_pick_demo')
    servo_path = os.path.join(package_share, 'config', 'piper_servo.yaml')
    follower_path = os.path.join(package_share, 'config', 'aruco_follow.yaml')
    moveit_config = (
        MoveItConfigsBuilder(
            'piper', package_name='piper_with_gripper_moveit'
        )
        .to_moveit_configs()
    )
    servo_parameters = {'moveit_servo': _load_yaml(servo_path)}

    dry_run = LaunchConfiguration('dry_run')
    add_table = LaunchConfiguration('add_table')
    desired_distance = LaunchConfiguration('desired_distance')
    max_linear_speed = LaunchConfiguration('max_linear_speed')

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='servo_node',
        output='screen',
        parameters=[
            servo_parameters,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
    )
    follower = Node(
        package='piper',
        executable='aruco_visual_follower',
        name='aruco_visual_follower',
        output='screen',
        parameters=[
            follower_path,
            {
                'desired_distance': ParameterValue(
                    desired_distance, value_type=float
                ),
                'max_linear_speed': ParameterValue(
                    max_linear_speed, value_type=float
                ),
            },
        ],
    )
    safety_bridge = Node(
        package='piper',
        executable='piper_servo_safety_bridge',
        name='piper_servo_safety_bridge',
        output='screen',
        parameters=[
            follower_path,
            {'dry_run': ParameterValue(dry_run, value_type=bool)},
        ],
    )
    collision_model = Node(
        package='piper',
        executable='piper_camera_collision_model',
        name='piper_camera_collision_model',
        output='screen',
        parameters=[
            follower_path,
            {'add_table': ParameterValue(add_table, value_type=bool)},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('add_table', default_value='false'),
        DeclareLaunchArgument('desired_distance', default_value='0.30'),
        DeclareLaunchArgument('max_linear_speed', default_value='0.01'),
        LogInfo(msg=(
            'ARUCO SERVO STACK: tracking and Servo execution start LOCKED. '
            'dry_run defaults to true and creates no /joint_commands '
            'publisher.'
        )),
        servo_node,
        follower,
        safety_bridge,
        TimerAction(period=2.0, actions=[collision_model]),
    ])
