"""
Run the measured takeaway-bag sequence on a physical PiPER.

No Gazebo process, entity service, or simulated grasp lock is used.  An exact
stage-specific acknowledgement is required before the task node is created.
The separately launched real trajectory bridge must also already be armed.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PICK_CONFIRMATION = "MOVE_REAL_PIPER_PICK_TEST"
FULL_CONFIRMATION = "MOVE_REAL_PIPER_FULL_PICK_PLACE"


def _float(context, name):
    value = float(LaunchConfiguration(name).perform(context))
    if not math.isfinite(value):
        raise RuntimeError(f"{name} must be finite")
    return value


def _boolean(context, name):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in {"true", "1", "yes", "on"}:
        return True
    if value in {"false", "0", "no", "off"}:
        return False
    raise RuntimeError(f"{name} must be true or false")


def _launch_setup(context, config_path):
    stage = LaunchConfiguration("stage").perform(context)
    if stage not in {"pick_lift_return", "full"}:
        raise RuntimeError(
            "stage must be pick_lift_return or full"
        )

    expected_confirmation = (
        PICK_CONFIRMATION
        if stage == "pick_lift_return"
        else FULL_CONFIRMATION
    )
    supplied_confirmation = LaunchConfiguration("confirmation").perform(
        context
    )
    if supplied_confirmation != expected_confirmation:
        raise RuntimeError(
            f"Physical execution blocked. For stage={stage}, pass "
            f"confirmation:={expected_confirmation} after completing the "
            "checklist in REAL_HARDWARE_ZH.md (or REAL_HARDWARE.md)."
        )

    bag_x = _float(context, "bag_x")
    bag_y = _float(context, "bag_y")
    bag_ground_z = _float(context, "bag_ground_z")
    bag_yaw = _float(context, "bag_yaw")
    pickup_surface_z = _float(context, "pickup_surface_z")
    place_x = _float(context, "place_x")
    place_y = _float(context, "place_y")
    place_surface_z = _float(context, "place_surface_z")
    lift_height = _float(context, "lift_height")
    gripper_force = _float(context, "gripper_force")
    use_perception_pose = _boolean(context, "use_perception_pose")
    perception_pose_semantics = LaunchConfiguration(
        "perception_pose_semantics"
    ).perform(context)
    bag_pose_timeout = _float(context, "bag_pose_timeout")
    bag_pose_max_age = _float(context, "bag_pose_max_age")

    if not 0.30 <= bag_x <= 0.65:
        raise RuntimeError(
            "bag_x must be in the measured [0.30, 0.65] m range"
        )
    if not -0.25 <= bag_y <= 0.25:
        raise RuntimeError("bag_y must be in [-0.25, 0.25] m")
    if not -0.20 <= bag_ground_z <= 0.30:
        raise RuntimeError("bag_ground_z is outside the guarded range")
    if not 0.01 <= lift_height <= 0.20:
        raise RuntimeError("lift_height must be in [0.01, 0.20] m")
    if not 0.5 <= gripper_force <= 3.0:
        raise RuntimeError("gripper_force must be in [0.5, 3.0]")
    if bag_pose_timeout <= 0.0 or bag_pose_max_age <= 0.0:
        raise RuntimeError(
            "bag_pose_timeout and bag_pose_max_age must be positive"
        )
    if perception_pose_semantics not in {
        "bag_origin", "handle_center", "handle_apex"
    }:
        raise RuntimeError(
            "perception_pose_semantics must be bag_origin, handle_center, "
            "or handle_apex"
        )
    if stage == "full" and math.hypot(place_x, place_y) < 0.10:
        raise RuntimeError("full-stage place target is invalid")

    place_after_pick = stage == "full"
    overrides = {
        "use_sim_time": False,
        "bag_x": bag_x,
        "bag_y": bag_y,
        "bag_ground_z": bag_ground_z,
        "bag_yaw": bag_yaw,
        "platform_z": pickup_surface_z - 0.02,
        "place_after_pick": place_after_pick,
        "return_to_grasp_before_release": not place_after_pick,
        "retreat_after_pick_only": not place_after_pick,
        "place_x": place_x,
        "place_y": place_y,
        "place_ground_z": place_surface_z,
        "drop_platform_x": place_x,
        "drop_platform_y": place_y,
        "drop_platform_z": place_surface_z - 0.02,
        "lift_target_bag_ground_z": bag_ground_z + lift_height,
        "gripper_force": gripper_force,
        "use_perception_pose": use_perception_pose,
        "perception_pose_semantics": perception_pose_semantics,
        "bag_pose_topic": LaunchConfiguration(
            "bag_pose_topic"
        ).perform(context),
        "bag_pose_frame": LaunchConfiguration(
            "bag_pose_frame"
        ).perform(context),
        "bag_pose_timeout": bag_pose_timeout,
        "bag_pose_max_age": bag_pose_max_age,
        "perception_lift_height": lift_height,
        "attach_moveit_object": place_after_pick,
        "use_preset_place_joints": _boolean(
            context, "use_preset_place_joints"
        ),
        "return_to_zero_after_pick": _boolean(
            context, "return_to_zero_after_pick"
        ),
    }

    summary = (
        f"REAL PIPER stage={stage}: bag base_link=(x={bag_x:.4f}, "
        f"y={bag_y:.4f}, ground_z={bag_ground_z:.4f}, yaw={bag_yaw:.4f}), "
        f"lift={lift_height:.3f} m, force={gripper_force:.2f}, "
        f"place=({place_x:.4f}, {place_y:.4f}, {place_surface_z:.4f}), "
        f"perception_pose={use_perception_pose} "
        f"semantics={perception_pose_semantics}. "
        "The task will move as soon as MoveIt accepts its first goal."
    )

    return [
        LogInfo(msg=summary),
        Node(
            package="piper_pick_demo",
            executable="pick_by_xyz",
            name="pick_takeaway_bag",
            parameters=[config_path, overrides],
            output="screen",
        ),
    ]


def generate_launch_description():
    package_share = get_package_share_directory("piper_pick_demo")
    config_path = os.path.join(
        package_share,
        "config",
        "takeaway_bag_pick_real.yaml",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "stage",
            default_value="pick_lift_return",
            description="pick_lift_return or full",
        ),
        DeclareLaunchArgument(
            "confirmation",
            default_value="",
            description="Exact physical-motion acknowledgement token.",
        ),
        DeclareLaunchArgument("bag_x", default_value="0.47"),
        DeclareLaunchArgument("bag_y", default_value="0.00"),
        DeclareLaunchArgument("bag_ground_z", default_value="0.00"),
        DeclareLaunchArgument(
            "bag_yaw", default_value="-1.57079632679"
        ),
        DeclareLaunchArgument(
            "pickup_surface_z", default_value="0.00"
        ),
        DeclareLaunchArgument("place_x", default_value="0.20"),
        DeclareLaunchArgument("place_y", default_value="0.50"),
        DeclareLaunchArgument("place_surface_z", default_value="-0.14"),
        DeclareLaunchArgument("lift_height", default_value="0.05"),
        DeclareLaunchArgument("gripper_force", default_value="1.0"),
        DeclareLaunchArgument(
            "use_perception_pose", default_value="false"
        ),
        DeclareLaunchArgument(
            "perception_pose_semantics", default_value="handle_apex"
        ),
        DeclareLaunchArgument(
            "bag_pose_topic", default_value="/takeaway_pick/target_pose"
        ),
        DeclareLaunchArgument("bag_pose_frame", default_value="base_link"),
        DeclareLaunchArgument("bag_pose_timeout", default_value="10.0"),
        DeclareLaunchArgument("bag_pose_max_age", default_value="2.0"),
        DeclareLaunchArgument(
            "use_preset_place_joints", default_value="true"
        ),
        DeclareLaunchArgument(
            "return_to_zero_after_pick", default_value="true"
        ),
        OpaqueFunction(
            function=_launch_setup,
            kwargs={"config_path": config_path},
        ),
    ])
