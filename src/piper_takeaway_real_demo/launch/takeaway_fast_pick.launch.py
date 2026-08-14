"""Guarded fast_v1 PiPER pick/lift preset for Go2 stability testing."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('piper_takeaway_real_demo')
    main_launch = os.path.join(
        share,
        'launch',
        'takeaway_vision_pick_hold.launch.py',
    )
    default_demo_config = os.path.join(
        share,
        'config',
        'takeaway_real_demo.yaml',
    )
    default_motion_config = os.path.join(
        share,
        'config',
        'takeaway_fast_motion.yaml',
    )

    arguments = [
        DeclareLaunchArgument('start_real_system', default_value='true'),
        DeclareLaunchArgument('start_realsense', default_value='true'),
        DeclareLaunchArgument('show_camera_view', default_value='true'),
        DeclareLaunchArgument('start_motion_task', default_value='false'),
        DeclareLaunchArgument('active_observation', default_value='true'),
        DeclareLaunchArgument('startup_safe_park', default_value='true'),
        DeclareLaunchArgument('confirmation', default_value=''),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('enable_depth', default_value='false'),
        DeclareLaunchArgument(
            'color_profile', default_value='640,480,6'
        ),
        DeclareLaunchArgument(
            'demo_config', default_value=default_demo_config
        ),
        DeclareLaunchArgument(
            'motion_config', default_value=default_motion_config
        ),
        DeclareLaunchArgument('lift_height', default_value='0.05'),
        DeclareLaunchArgument('hold_seconds', default_value='10.0'),
        DeclareLaunchArgument('gripper_force', default_value='1.0'),
        DeclareLaunchArgument(
            'gripper_pregrasp_open', default_value='0.020'
        ),
        DeclareLaunchArgument(
            'gripper_release_open', default_value='0.020'
        ),
        # Geometry verified by the 2026-08-10 complete autonomous trial.
        DeclareLaunchArgument('grasp_pitch', default_value='1.50'),
        DeclareLaunchArgument(
            'lift_pitch_offset', default_value='0.0'
        ),
        DeclareLaunchArgument(
            'reference_bag_yaw', default_value='-1.57079632679'
        ),
        DeclareLaunchArgument(
            'return_to_zero_before_pick', default_value='false'
        ),
        DeclareLaunchArgument(
            'use_sim_joint_limits', default_value='true'
        ),
        # The bridge continues to reject any plan above 0.35 rad/s and caps
        # each 50 Hz command step to 0.007 rad.  The SDK speed percentage is
        # raised only enough to track the faster, still-guarded trajectory.
        DeclareLaunchArgument(
            'max_planned_joint_speed', default_value='0.35'
        ),
        DeclareLaunchArgument('max_command_step', default_value='0.007'),
        DeclareLaunchArgument('arm_speed_percent', default_value='10.0'),
        DeclareLaunchArgument(
            'gripper_speed_percent', default_value='5.0'
        ),
    ]

    run = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(main_launch),
        launch_arguments={
            name: LaunchConfiguration(name)
            for name in (
                'start_real_system',
                'start_realsense',
                'show_camera_view',
                'start_motion_task',
                'active_observation',
                'startup_safe_park',
                'confirmation',
                'can_port',
                'use_rviz',
                'enable_depth',
                'color_profile',
                'demo_config',
                'motion_config',
                'lift_height',
                'hold_seconds',
                'gripper_force',
                'gripper_pregrasp_open',
                'gripper_release_open',
                'grasp_pitch',
                'lift_pitch_offset',
                'reference_bag_yaw',
                'return_to_zero_before_pick',
                'use_sim_joint_limits',
                'max_planned_joint_speed',
                'max_command_step',
                'arm_speed_percent',
                'gripper_speed_percent',
            )
        }.items(),
    )

    return LaunchDescription(arguments + [
        LogInfo(msg=(
            'FAST_V1 PROFILE SELECTED: arm/lift scales are 0.06/0.05, '
            'bridge limit is 0.35 rad/s, and physical execution remains '
            'locked until explicitly armed.'
        )),
        run,
    ])
