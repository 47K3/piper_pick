"""Launch the preview, lift test, or full physical-carton task."""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


PICK_TEST_TOKEN = "MOVE_REAL_CARTON_PICK_TEST"
FULL_TOKEN = "MOVE_REAL_CARTON_PICK_PLACE_REVERSE"


def _load_parameters(path):
    with open(path, "r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    try:
        return document["pick_cube_real_node"]["ros__parameters"]
    except (KeyError, TypeError) as exc:
        raise RuntimeError(
            "Config must contain pick_cube_real_node.ros__parameters"
        ) from exc


def _finite(parameters, name):
    value = float(parameters[name])
    if not math.isfinite(value):
        raise RuntimeError(f"{name} must be finite")
    return value


def _validate_physical_config(parameters):
    if not parameters.get("measurements_confirmed", False):
        raise RuntimeError(
            "Physical motion blocked: edit the YAML with measured values, run "
            "check_config.py, then set measurements_confirmed: true."
        )
    if abs(_finite(parameters, "box_y") + 0.39) > 0.03:
        raise RuntimeError("box_y must remain within 3 cm of the supplied -0.39 m")
    if _finite(parameters, "place_x") < 0.15:
        raise RuntimeError("place_x must be at least +0.15 m")
    if not 0.0 < _finite(parameters, "box_mass_kg") <= 0.30:
        raise RuntimeError("box_mass_kg must be in (0, 0.30] kg")
    feature = _finite(parameters, "box_grasp_width")
    opening = _finite(parameters, "physical_gripper_max_opening")
    commanded_opening = 2.0 * _finite(parameters, "gripper_open_half_width")
    clearance = _finite(parameters, "minimum_insertion_clearance")
    tight_fit = bool(parameters.get("flexible_carton_tight_fit", False))
    if not 0.0 < opening <= 0.070:
        raise RuntimeError("physical_gripper_max_opening must be in (0, 0.070] m")
    if not 0.0 <= clearance <= 0.005:
        raise RuntimeError("minimum_insertion_clearance must be in [0, 0.005] m")
    if clearance < 0.003 and not tight_fit:
        raise RuntimeError(
            "Clearance below 3 mm requires flexible_carton_tight_fit: true"
        )
    if feature + clearance > opening:
        raise RuntimeError(
            "The carton width plus configured clearance exceeds the gripper opening"
        )
    if feature + clearance > commanded_opening:
        raise RuntimeError(
            "The carton width plus configured clearance exceeds the commanded opening"
        )
    if abs(feature - _finite(parameters, "box_size_x")) > 0.005:
        raise RuntimeError(
            "box_grasp_width must match box_size_x because the fingers close "
            "along base_link X in the configured top-down pose"
        )
    compression = _finite(parameters, "grip_compression")
    if not 0.0005 <= compression <= 0.003:
        raise RuntimeError("grip_compression must be in [0.0005, 0.003] m")
    if tight_fit and (
        _finite(parameters, "gripper_effort") > 0.8
        or compression > 0.0015
        or _finite(parameters, "arm_velocity_scale") > 0.02
        or _finite(parameters, "cartesian_step") > 0.005
    ):
        raise RuntimeError(
            "Tight-fit mode requires effort<=0.8, compression<=0.0015 m, "
            "arm velocity<=0.02 and Cartesian step<=0.005 m"
        )
    if abs(_finite(parameters, "approach_offset_x")) > 1.0e-6 or abs(
        _finite(parameters, "approach_offset_y")
    ) > 1.0e-6:
        raise RuntimeError("top-down approach offsets X/Y must both be zero")
    if not 0.5 <= _finite(parameters, "gripper_effort") <= 3.0:
        raise RuntimeError("gripper_effort must be in [0.5, 3.0]")
    if _finite(parameters, "arm_velocity_scale") > 0.03:
        raise RuntimeError("first-task arm_velocity_scale must be <= 0.03")
    if _finite(parameters, "arm_acceleration_scale") > 0.005:
        raise RuntimeError("first-task arm_acceleration_scale must be <= 0.005")


def _launch_setup(context):
    stage = LaunchConfiguration("stage").perform(context).strip()
    if stage not in {"preview", "pick_test", "full"}:
        raise RuntimeError("stage must be preview, pick_test, or full")

    config_file = LaunchConfiguration("config_file").perform(context)
    parameters = _load_parameters(config_file)
    execute = stage != "preview"
    if execute:
        expected = PICK_TEST_TOKEN if stage == "pick_test" else FULL_TOKEN
        supplied = LaunchConfiguration("confirmation").perform(context)
        if supplied != expected:
            raise RuntimeError(
                f"Physical motion blocked. After the README_ZH.md checklist, "
                f"pass confirmation:={expected}"
            )
        _validate_physical_config(parameters)

    mode_text = (
        "PLAN-ONLY preview: no trajectory is executed"
        if not execute
        else f"PHYSICAL MOTION stage={stage}"
    )
    return [
        LogInfo(msg=mode_text),
        Node(
            package="pick_cube_real",
            executable="pick_cube_real_node",
            name="pick_cube_real_node",
            output="screen",
            parameters=[config_file, {
                "stage": stage,
                "execute_motion": execute,
            }],
        ),
    ]


def generate_launch_description():
    package_share = get_package_share_directory("pick_cube_real")
    default_config = os.path.join(
        package_share, "config", "pick_cube_real.yaml"
    )
    return LaunchDescription([
        DeclareLaunchArgument("stage", default_value="preview"),
        DeclareLaunchArgument("confirmation", default_value=""),
        DeclareLaunchArgument("config_file", default_value=default_config),
        OpaqueFunction(function=_launch_setup),
    ])
