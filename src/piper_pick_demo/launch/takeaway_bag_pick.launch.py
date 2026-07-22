from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("piper_pick_demo")
    model_path = os.path.join(package_share, "models", "takeaway_bag.sdf")
    config_path = os.path.join(package_share, "config", "takeaway_bag_pick.yaml")

    bag_x = LaunchConfiguration("bag_x")
    bag_y = LaunchConfiguration("bag_y")
    bag_ground_z = LaunchConfiguration("bag_ground_z")
    bag_yaw = LaunchConfiguration("bag_yaw")

    spawn_bag = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "takeaway_bag",
            "-file", model_path,
            "-x", bag_x,
            "-y", bag_y,
            "-z", bag_ground_z,
            "-Y", bag_yaw,
        ],
        output="screen",
    )

    pick_bag = Node(
        package="piper_pick_demo",
        executable="pick_by_xyz",
        name="pick_takeaway_bag",
        parameters=[
            config_path,
            {
                "bag_x": ParameterValue(bag_x, value_type=float),
                "bag_y": ParameterValue(bag_y, value_type=float),
                "bag_ground_z": ParameterValue(bag_ground_z, value_type=float),
                "bag_yaw": ParameterValue(bag_yaw, value_type=float),
            },
        ],
        output="screen",
    )

    start_pick_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_bag,
            on_exit=[TimerAction(period=2.0, actions=[pick_bag])],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument("bag_x", default_value="0.32"),
        DeclareLaunchArgument("bag_y", default_value="0.00"),
        DeclareLaunchArgument("bag_ground_z", default_value="0.00"),
        DeclareLaunchArgument("bag_yaw", default_value="1.57079632679"),
        start_pick_after_spawn,
        spawn_bag,
    ])
