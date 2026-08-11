import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# The URDF-integrated Piper adapter and pickup platform end at this world Z.
MOUNT_SURFACE_WORLD_Z = "0.44"

# The official URDF's base link sits near the body centre. The static URDF
# bakes in a 0.8/-1.6 rad thigh/calf standing pose; this base height puts the
# feet at ground level and the body below the mounting adapter.
GO2_BASE_WORLD_Z = "0.32"

# Fixed receiving platform on Go2's left side. Its SDF top is at world Z 0.30.
DROP_PLATFORM_X = "0.20"
DROP_PLATFORM_Y = "0.50"


def generate_launch_description():
    demo_share = get_package_share_directory("piper_pick_demo")
    go2_share = get_package_share_directory("go2_description")
    piper_gazebo_share = get_package_share_directory("piper_gazebo")
    model_paths = [
        os.path.dirname(go2_share),
        os.path.join(demo_share, "models"),
        "/usr/share/gazebo-11/models",
    ]
    existing_model_path = os.environ.get("GAZEBO_MODEL_PATH")
    if existing_model_path:
        model_paths.append(existing_model_path)
    gazebo_model_path = os.pathsep.join(model_paths)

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
            "use_gui": LaunchConfiguration("use_gui"),
            "world": os.path.join(
                demo_share,
                "worlds",
                "go2_piper.world",
            ),
        }.items(),
    )

    spawn_go2 = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "go2_official",
            "-file", os.path.join(
                go2_share,
                "urdf",
                "go2_description_static.urdf",
            ),
            "-z", GO2_BASE_WORLD_Z,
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
            "-x", "0.60",
            "-y", "0.0",
        ],
        condition=IfCondition(
            LaunchConfiguration("spawn_pickup_platform")
        ),
        output="screen",
    )

    spawn_drop_platform = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", "takeaway_drop_platform",
            "-file", os.path.join(
                demo_share,
                "models",
                "drop_platform.sdf",
            ),
            "-x", DROP_PLATFORM_X,
            "-y", DROP_PLATFORM_Y,
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_gui", default_value="true"),
        DeclareLaunchArgument(
            "spawn_pickup_platform",
            default_value="true",
            description=(
                "Spawn the fixed pickup platform. Disable when a per-trial "
                "scene manager owns the randomized platform lifecycle."
            ),
        ),
        # Gazebo converts package://go2_description mesh URIs to
        # model://go2_description. Add the parent of the package share
        # directory so Gazebo Classic can resolve those converted URIs.
        SetEnvironmentVariable(
            name="GAZEBO_MODEL_PATH",
            value=gazebo_model_path,
        ),
        # The scene is fully local. Avoid blocking Gazebo startup on the
        # legacy online model database when WSL has limited network access.
        SetEnvironmentVariable(
            name="GAZEBO_MODEL_DATABASE_URI",
            value="",
        ),
        piper_launch,
        # spawn_entity.py waits for Gazebo's factory service; the small delay
        # also keeps the startup log and entity creation order deterministic.
        TimerAction(
            period=1.0,
            actions=[
                spawn_go2,
                spawn_pickup_platform,
                spawn_drop_platform,
            ],
        ),
    ])
