"""Search for a wide-randomized bag and run the full Go2 pick cycle."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    demo_share = get_package_share_directory('piper_pick_demo')
    observer_config = os.path.join(
        demo_share,
        'config/active_observation_wide_go2_sim.yaml',
    )

    pick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                demo_share,
                'launch/go2_takeaway_bag_pick.launch.py',
            )
        ),
        launch_arguments={
            'randomize_bag_pose': 'true',
            'randomize_platform_height': 'true',
            'random_seed': LaunchConfiguration('random_seed'),
            'random_bag_x_min': '0.45',
            'random_bag_x_max': '0.64',
            'random_bag_y_min': '-0.10',
            'random_bag_y_max': '0.10',
            'random_bag_yaw_min': '1.39626340160',
            'random_bag_yaw_max': '1.74532925199',
            # Keep the bag-bottom base_link Z in [-0.08, +0.08] m. This is
            # the validated perception/manipulation envelope; wider values
            # remain available through takeaway_bag_pick.launch.py for stress
            # testing but must not be mixed into the stability benchmark.
            'random_platform_height_min': '0.36',
            'random_platform_height_max': '0.52',
            'use_perception_pose': 'true',
            'bag_pose_topic': '/piper_active_observation/target',
            'bag_pose_timeout': '180.0',
            'bag_pose_max_age': '2.0',
            'perception_use_configured_lift_target': 'true',
            'lift_target_bag_ground_world_z': '0.56',
            'robust_scene_setup': 'true',
            'return_to_zero_before_pick': 'false',
            'move_to_named_pregrasp': 'false',
            'place_after_pick': 'true',
            'return_to_zero_after_pick': 'true',
        }.items(),
    )
    camera_collision = Node(
        package='piper',
        executable='piper_camera_collision_model',
        name='piper_camera_collision_model',
        output='screen',
        parameters=[observer_config],
    )
    observer = Node(
        package='piper_pick_demo',
        executable='active_observation',
        name='piper_active_observation',
        output='screen',
        parameters=[observer_config],
    )
    starter = Node(
        package='piper_pick_demo',
        executable='sim_active_observation_starter.py',
        name='sim_active_observation_starter',
        output='screen',
        parameters=[observer_config],
    )

    return LaunchDescription([
        DeclareLaunchArgument('random_seed', default_value='20260807'),
        DeclareLaunchArgument('trial_index', default_value='0'),
        LogInfo(msg=[
            'WIDE GO2 VISUAL PICK trial=',
            LaunchConfiguration('trial_index'),
            ' seed=',
            LaunchConfiguration('random_seed'),
            ': bag x=0.45..0.64m, y=-0.10..0.10m, yaw=+/-10deg; ',
            'platform top=0.36..0.52m; active observation samples only while ',
            'stationary and latches a stable target before returning safe_park.',
        ]),
        camera_collision,
        observer,
        pick,
        TimerAction(period=4.0, actions=[starter]),
    ])
