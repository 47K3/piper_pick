"""Run one reproducible wide-range active-observation Gazebo trial."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    demo_share = get_package_share_directory('piper_pick_demo')
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                demo_share,
                'launch/piper_active_observation_sim.launch.py',
            )
        ),
        launch_arguments={
            'config_file': os.path.join(
                demo_share,
                'config/active_observation_wide_sim.yaml',
            ),
            'use_gui': LaunchConfiguration('use_gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'randomize_marker_pose': 'true',
            'random_seed': LaunchConfiguration('random_seed'),
            'random_trial_index': LaunchConfiguration(
                'random_trial_index'
            ),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('random_seed', default_value='20260807'),
        DeclareLaunchArgument('random_trial_index', default_value='0'),
        LogInfo(msg=(
            'WIDE RANDOMIZED ACTIVE OBSERVATION: Gazebo-only target range '
            'x=+/-0.30m, y=+/-0.10m, z=0.28..0.50m with a three-row scan.'
        )),
        base_launch,
    ])
