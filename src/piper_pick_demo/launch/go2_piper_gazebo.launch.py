import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


# The proxy's mounting plate and the pickup platform both end at this world Z.
MOUNT_SURFACE_WORLD_Z = "0.44"


def generate_launch_description():
    demo_share = get_package_share_directory("piper_pick_demo")
    piper_gazebo_share = get_package_share_directory("piper_gazebo")

    piper_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                piper_gazebo_share,
                "launch",
                "piper_with_gripper",
                "piper_gazebo.launch.py",
            )
        ),
        launch_arguments={
            "robot_x": "0.0",
            "robot_y": "0.0",
            "robot_z": MOUNT_SURFACE_WORLD_Z,
            "robot_yaw": "0.0",
        }.items(),
    )

    spawn_go2 = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "go2_static_proxy",
            "-file", os.path.join(
                demo_share,
                "models",
                "go2_static_proxy.sdf",
            ),
        ],
        output="screen",
    )

    spawn_pickup_platform = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "takeaway_pickup_platform",
            "-file", os.path.join(
                demo_share,
                "models",
                "pickup_platform.sdf",
            ),
            "-x", "0.45",
            "-y", "0.0",
        ],
        output="screen",
    )

    return LaunchDescription([
        piper_launch,
        # spawn_entity.py waits for Gazebo's factory service; the small delay
        # also keeps the startup log and entity creation order deterministic.
        TimerAction(
            period=1.0,
            actions=[spawn_go2, spawn_pickup_platform],
        ),
    ])
