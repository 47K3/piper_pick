import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


MOUNT_SURFACE_WORLD_Z = "0.44"
PLATFORM_X = "0.60"
DROP_PLATFORM_X = "0.20"
DROP_PLATFORM_Y = "0.50"
DROP_PLATFORM_SURFACE_WORLD_Z = "0.30"
LIFT_TARGET_BAG_GROUND_WORLD_Z = "0.56"
PLACE_X = DROP_PLATFORM_X
PLACE_Y = DROP_PLATFORM_Y


def generate_launch_description():
    demo_share = get_package_share_directory("piper_pick_demo")
    perception_config = os.path.join(
        demo_share, "config", "takeaway_perception_go2_sim.yaml"
    )

    forwarded_arguments = {
        "support_surface_world_z": MOUNT_SURFACE_WORLD_Z,
        "piper_base_world_z": MOUNT_SURFACE_WORLD_Z,
        "lift_target_bag_ground_world_z": LaunchConfiguration(
            "lift_target_bag_ground_world_z"
        ),
        "platform_x": PLATFORM_X,
        "platform_y": "0.00",
        "manage_pickup_platform": "true",
        "bag_x": LaunchConfiguration("bag_x"),
        "bag_y": LaunchConfiguration("bag_y"),
        "bag_ground_z": LaunchConfiguration("bag_ground_z"),
        "bag_yaw": LaunchConfiguration("bag_yaw"),
        "randomize_bag_pose": LaunchConfiguration(
            "randomize_bag_pose"
        ),
        "randomize_platform_height": LaunchConfiguration(
            "randomize_platform_height"
        ),
        "return_to_zero_before_pick": LaunchConfiguration(
            "return_to_zero_before_pick"
        ),
        "move_to_named_pregrasp": LaunchConfiguration(
            "move_to_named_pregrasp"
        ),
        "robust_scene_setup": LaunchConfiguration(
            "robust_scene_setup"
        ),
        "zero_named_target": LaunchConfiguration("zero_named_target"),
        "use_perception_pose": LaunchConfiguration(
            "use_perception_pose"
        ),
        "perception_pose_semantics": "handle_center",
        "bag_pose_topic": LaunchConfiguration("bag_pose_topic"),
        "bag_pose_frame": "base_link",
        "bag_pose_timeout": LaunchConfiguration("bag_pose_timeout"),
        "bag_pose_max_age": LaunchConfiguration("bag_pose_max_age"),
        "perception_lift_height": LaunchConfiguration(
            "perception_lift_height"
        ),
        "perception_use_configured_lift_target": LaunchConfiguration(
            "perception_use_configured_lift_target"
        ),
        "place_after_pick": LaunchConfiguration("place_after_pick"),
        "return_to_zero_after_pick": LaunchConfiguration(
            "return_to_zero_after_pick"
        ),
        "place_x": PLACE_X,
        "place_y": PLACE_Y,
        "place_surface_world_z": DROP_PLATFORM_SURFACE_WORLD_Z,
        "transport_min_bag_ground_z": LaunchConfiguration(
            "transport_min_bag_ground_z"
        ),
        "place_descent_steps": LaunchConfiguration(
            "place_descent_steps"
        ),
        "place_release_clearance": LaunchConfiguration(
            "place_release_clearance"
        ),
        "place_retreat_distance": LaunchConfiguration(
            "place_retreat_distance"
        ),
        "place_retreat_steps": LaunchConfiguration(
            "place_retreat_steps"
        ),
        "random_seed": LaunchConfiguration("random_seed"),
        "random_bag_x_min": LaunchConfiguration("random_bag_x_min"),
        "random_bag_x_max": LaunchConfiguration("random_bag_x_max"),
        "random_bag_y_min": LaunchConfiguration("random_bag_y_min"),
        "random_bag_y_max": LaunchConfiguration("random_bag_y_max"),
        "random_bag_yaw_min": LaunchConfiguration(
            "random_bag_yaw_min"
        ),
        "random_bag_yaw_max": LaunchConfiguration(
            "random_bag_yaw_max"
        ),
        "random_platform_height_min": LaunchConfiguration(
            "random_platform_height_min"
        ),
        "random_platform_height_max": LaunchConfiguration(
            "random_platform_height_max"
        ),
    }

    return LaunchDescription([
        DeclareLaunchArgument("bag_x", default_value="0.47"),
        DeclareLaunchArgument("bag_y", default_value="0.00"),
        DeclareLaunchArgument("bag_ground_z", default_value="0.00"),
        DeclareLaunchArgument(
            "bag_yaw",
            default_value="1.57079632679",
        ),
        DeclareLaunchArgument(
            "randomize_bag_pose",
            default_value="false",
        ),
        DeclareLaunchArgument(
            "randomize_platform_height",
            default_value=LaunchConfiguration("randomize_bag_pose"),
        ),
        DeclareLaunchArgument(
            "return_to_zero_before_pick",
            default_value="true",
        ),
        DeclareLaunchArgument(
            "move_to_named_pregrasp",
            default_value="true",
        ),
        DeclareLaunchArgument(
            "robust_scene_setup",
            default_value="false",
        ),
        DeclareLaunchArgument("zero_named_target", default_value="zero"),
        DeclareLaunchArgument(
            "use_perception_pose",
            default_value="false",
            description=(
                "Start D435 ArUco recognition and feed the measured handle "
                "centre into the existing MoveIt takeaway-bag task."
            ),
        ),
        DeclareLaunchArgument("bag_pose_timeout", default_value="20.0"),
        DeclareLaunchArgument("bag_pose_max_age", default_value="1.0"),
        DeclareLaunchArgument(
            "bag_pose_topic",
            default_value="/takeaway_perception/handle_pose_base",
        ),
        DeclareLaunchArgument(
            "perception_lift_height", default_value="0.12"
        ),
        DeclareLaunchArgument(
            "perception_use_configured_lift_target",
            default_value="false",
        ),
        DeclareLaunchArgument("place_after_pick", default_value="true"),
        DeclareLaunchArgument(
            "return_to_zero_after_pick",
            default_value="true",
        ),
        DeclareLaunchArgument(
            "transport_min_bag_ground_z",
            default_value="0.10",
        ),
        DeclareLaunchArgument(
            "lift_target_bag_ground_world_z",
            default_value=LIFT_TARGET_BAG_GROUND_WORLD_Z,
            description=(
                "World Z reached by the bag bottom after the dynamic lift."
            ),
        ),
        DeclareLaunchArgument("place_descent_steps", default_value="4"),
        DeclareLaunchArgument(
            "place_release_clearance",
            default_value="0.02",
        ),
        DeclareLaunchArgument("place_retreat_distance", default_value="0.03"),
        DeclareLaunchArgument("place_retreat_steps", default_value="3"),
        DeclareLaunchArgument("random_seed", default_value="42"),
        DeclareLaunchArgument("random_bag_x_min", default_value="0.475"),
        DeclareLaunchArgument("random_bag_x_max", default_value="0.60"),
        DeclareLaunchArgument("random_bag_y_min", default_value="-0.07"),
        DeclareLaunchArgument("random_bag_y_max", default_value="0.07"),
        DeclareLaunchArgument(
            "random_bag_yaw_min",
            default_value="1.39626340160",
        ),
        DeclareLaunchArgument(
            "random_bag_yaw_max",
            default_value="1.74532925199",
        ),
        DeclareLaunchArgument(
            "random_platform_height_min",
            default_value="0.32",
        ),
        DeclareLaunchArgument(
            "random_platform_height_max",
            default_value="0.56",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    demo_share,
                    "launch",
                    "go2w_takeaway_integration.launch.py",
                )
            ),
            condition=IfCondition(LaunchConfiguration("use_perception_pose")),
            launch_arguments={
                "config_file": perception_config,
                "use_sim_time": "true",
                "start_aruco_detector": "true",
                "marker_id": "582",
                "marker_size": "0.05",
                "target_frame": "base_link",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    demo_share,
                    "launch",
                    "takeaway_bag_pick.launch.py",
                )
            ),
            launch_arguments=forwarded_arguments.items(),
        ),
    ])
