import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _finite_float(context, argument_name):
    value = float(LaunchConfiguration(argument_name).perform(context))
    if not math.isfinite(value):
        raise ValueError(f"{argument_name} must be a finite number")
    return value


def _launch_setup(context, model_path, config_path):
    bag_x = _finite_float(context, "bag_x")
    bag_y = _finite_float(context, "bag_y")
    bag_ground_z = _finite_float(context, "bag_ground_z")
    bag_yaw = _finite_float(context, "bag_yaw")
    support_surface_world_z = _finite_float(
        context,
        "support_surface_world_z",
    )
    bag_world_z = support_surface_world_z + bag_ground_z

    spawn_bag = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "takeaway_bag",
            "-file", model_path,
            "-x", str(bag_x),
            "-y", str(bag_y),
            "-z", str(bag_world_z),
            "-Y", str(bag_yaw),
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
                "bag_x": bag_x,
                "bag_y": bag_y,
                # This remains relative to Piper's base_link. Only Gazebo
                # receives the support-surface world-height offset.
                "bag_ground_z": bag_ground_z,
                "bag_yaw": bag_yaw,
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

    return [
        start_pick_after_spawn,
        spawn_bag,
    ]


def generate_launch_description():
    package_share = get_package_share_directory("piper_pick_demo")
    model_path = os.path.join(package_share, "models", "takeaway_bag.sdf")
    config_path = os.path.join(package_share, "config", "takeaway_bag_pick.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("bag_x", default_value="0.32"),
        DeclareLaunchArgument("bag_y", default_value="0.00"),
        DeclareLaunchArgument("bag_ground_z", default_value="0.00"),
        DeclareLaunchArgument("bag_yaw", default_value="1.57079632679"),
        DeclareLaunchArgument(
            "support_surface_world_z",
            default_value="0.00",
            description=(
                "World Z of the surface supporting the bag. "
                "bag_ground_z stays relative to base_link."
            ),
        ),
        OpaqueFunction(
            function=_launch_setup,
            kwargs={
                "model_path": model_path,
                "config_path": config_path,
            },
        ),
    ])
