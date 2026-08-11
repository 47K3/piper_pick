"""Start the isolated Go2-Piper Gazebo and MoveIt experiment scene."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    demo_share = get_package_share_directory('piper_pick_demo')
    moveit_config = (
        MoveItConfigsBuilder(
            'piper', package_name='piper_with_gripper_moveit'
        )
        .to_moveit_configs()
    )
    gazebo_scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                demo_share,
                'launch/go2_piper_gazebo.launch.py',
            )
        ),
        launch_arguments={
            'use_gui': LaunchConfiguration('use_gui'),
            # The per-trial scene manager is the sole owner of the pickup
            # platform. Avoid racing a delayed fixed-platform spawn at startup.
            'spawn_pickup_platform': 'false',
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
    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true'),
        gazebo_scene,
        TimerAction(period=4.0, actions=[move_group]),
    ])
