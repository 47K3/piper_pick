import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


MOUNT_SURFACE_WORLD_Z = "0.44"


def generate_launch_description():
    demo_share = get_package_share_directory("piper_pick_demo")

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    demo_share,
                    "launch",
                    "takeaway_bag_pick.launch.py",
                )
            ),
            launch_arguments={
                "support_surface_world_z": MOUNT_SURFACE_WORLD_Z,
            }.items(),
        ),
    ])
