"""Launch preview, grasp-only, lift-test, or full physical-carton stages."""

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


GRASP_TEST_TOKEN = "MOVE_REAL_CARTON_GRASP_TEST"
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


def _gripper_calibration(parameters):
    half_1 = _finite(parameters, "gripper_calibration_half_width_1")
    gap_1 = _finite(parameters, "gripper_calibration_measured_gap_1")
    half_2 = _finite(parameters, "gripper_calibration_half_width_2")
    gap_2 = _finite(parameters, "gripper_calibration_measured_gap_2")
    if not 0.0 <= half_1 < half_2 <= 0.040:
        raise RuntimeError(
            "gripper calibration half-widths must satisfy "
            "0 <= point 1 < point 2 <= 0.040 m"
        )
    if not 0.0 <= gap_1 < gap_2 <= 0.120:
        raise RuntimeError(
            "gripper calibration measured gaps must be increasing and "
            "within [0, 0.120] m"
        )
    slope = (gap_2 - gap_1) / (half_2 - half_1)
    if not 0.5 <= slope <= 4.0:
        raise RuntimeError(
            "gripper gap calibration slope is implausible; recheck metres vs millimetres"
        )
    offset = gap_1 - slope * half_1
    return slope, offset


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
    if not parameters.get("gripper_gap_calibration_confirmed", False):
        raise RuntimeError(
            "Physical motion blocked: replace both gripper measured-gap "
            "placeholders and set gripper_gap_calibration_confirmed: true."
        )
    feature = _finite(parameters, "box_grasp_width")
    rated_stroke = _finite(parameters, "physical_gripper_max_opening")
    gripper_open = _finite(parameters, "gripper_open_half_width")
    commanded_stroke = 2.0 * gripper_open
    clearance = _finite(parameters, "minimum_insertion_clearance")
    tight_fit = bool(parameters.get("flexible_carton_tight_fit", False))
    if not 0.0 < rated_stroke <= 0.080:
        raise RuntimeError("physical_gripper_max_opening must be in (0, 0.080] m")
    if not 0.0 < gripper_open <= 0.040:
        raise RuntimeError("gripper_open_half_width must be in (0, 0.040] m")
    if commanded_stroke > rated_stroke + 1.0e-9:
        raise RuntimeError(
            "the requested model opening exceeds the vendor-rated SDK stroke"
        )
    slope, offset = _gripper_calibration(parameters)
    calibrated_open_gap = offset + slope * gripper_open
    if not 0.0 <= clearance <= 0.005:
        raise RuntimeError("minimum_insertion_clearance must be in [0, 0.005] m")
    if clearance < 0.003 and not tight_fit:
        raise RuntimeError(
            "Clearance below 3 mm requires flexible_carton_tight_fit: true"
        )
    if feature + clearance > calibrated_open_gap:
        raise RuntimeError(
            "The carton width plus clearance exceeds the calibrated clear gap "
            "at gripper_open_half_width"
        )
    if abs(feature - _finite(parameters, "box_size_x")) > 0.005:
        raise RuntimeError(
            "box_grasp_width must match box_size_x because the fingers close "
            "along base_link X in the configured top-down pose"
        )
    compression = _finite(parameters, "grip_compression")
    if not 0.0005 <= compression <= 0.003:
        raise RuntimeError("grip_compression must be in [0.0005, 0.003] m")
    commanded_hold_gap = feature - 2.0 * compression
    gripper_hold = (commanded_hold_gap - offset) / slope
    if not 0.0 <= gripper_hold < gripper_open:
        raise RuntimeError(
            "calibration maps the requested contact target outside the usable "
            "joint7 range"
        )
    force_limited_grasp = bool(
        parameters.get("force_limited_grasp", False)
    )
    force_close_target = _finite(
        parameters, "force_close_target_half_width"
    )
    if not 0.0 <= force_close_target < gripper_open:
        raise RuntimeError(
            "force_close_target_half_width must be in [0, gripper_open)"
        )
    if force_limited_grasp and force_close_target + 0.005 > gripper_hold:
        raise RuntimeError(
            "force close target must be at least 5 mm below the calibrated "
            "nominal hold target"
        )
    if not 0.0 < _finite(parameters, "gripper_feedback_timeout") <= 2.0:
        raise RuntimeError("gripper_feedback_timeout must be in (0, 2] s")
    if not 0.0002 <= _finite(
        parameters, "minimum_contact_stall_gap"
    ) <= 0.003:
        raise RuntimeError("minimum_contact_stall_gap must be in [0.2, 3] mm")
    if not 0.002 <= _finite(
        parameters, "minimum_force_contact_stall_half_width"
    ) <= 0.020:
        raise RuntimeError(
            "minimum_force_contact_stall_half_width must be in [2, 20] mm"
        )
    if not 0.0002 <= _finite(
        parameters, "minimum_force_close_travel_half_width"
    ) <= 0.003:
        raise RuntimeError(
            "minimum_force_close_travel_half_width must be in [0.2, 3] mm"
        )
    if not 0.001 <= _finite(
        parameters, "maximum_contact_compression"
    ) <= 0.010:
        raise RuntimeError(
            "maximum_contact_compression must be in [1, 10] mm"
        )
    if not 0.0 <= _finite(
        parameters, "maximum_contact_gap_above_width"
    ) <= 0.005:
        raise RuntimeError(
            "maximum_contact_gap_above_width must be in [0, 5] mm"
        )
    if not 0.2 <= _finite(
        parameters, "contact_settle_sample_seconds"
    ) <= 2.0:
        raise RuntimeError(
            "contact_settle_sample_seconds must be in [0.2, 2] s"
        )
    if not 0.0001 <= _finite(
        parameters, "maximum_contact_settle_motion"
    ) <= 0.002:
        raise RuntimeError(
            "maximum_contact_settle_motion must be in [0.1, 2] mm"
        )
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
    if stage not in {"preview", "grasp_test", "pick_test", "full"}:
        raise RuntimeError(
            "stage must be preview, grasp_test, pick_test, or full"
        )

    config_file = LaunchConfiguration("config_file").perform(context)
    parameters = _load_parameters(config_file)
    execute = stage != "preview"
    if execute:
        expected = {
            "grasp_test": GRASP_TEST_TOKEN,
            "pick_test": PICK_TEST_TOKEN,
            "full": FULL_TOKEN,
        }[stage]
        supplied = LaunchConfiguration("confirmation").perform(context)
        if supplied != expected:
            raise RuntimeError(
                f"Physical motion blocked. After the README_ZH.md checklist, "
                f"pass confirmation:={expected}"
            )
        _validate_physical_config(parameters)
        if stage in {"pick_test", "full"} and not parameters.get(
            "grasp_test_completed", False
        ):
            raise RuntimeError(
                "Physical lift blocked: complete grasp_test without lifting, "
                "inspect both finger contacts, then set grasp_test_completed: true."
            )
        if stage == "full" and not parameters.get(
            "pick_test_completed", False
        ):
            raise RuntimeError(
                "Full transfer blocked: complete pick_test first, then set "
                "pick_test_completed: true."
            )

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
