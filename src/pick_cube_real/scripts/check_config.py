#!/usr/bin/env python3
"""Offline dimensional and workspace checks for the real carton task."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

import yaml


REQUIRED_NUMBERS = (
    "box_x", "box_y", "pickup_surface_z", "box_size_x", "box_size_y",
    "box_size_z", "box_mass_kg", "box_grasp_width",
    "physical_gripper_max_opening", "gripper_open_half_width",
    "minimum_insertion_clearance",
    "grasp_x", "grasp_y", "grasp_z",
    "grasp_roll", "grasp_pitch", "grasp_yaw", "grip_compression",
    "gripper_effort",
    "approach_offset_x", "approach_offset_y", "approach_offset_z",
    "pick_lift_distance", "place_x", "place_y", "place_surface_z",
    "release_clearance", "transport_extra_clearance", "workspace_min_x",
    "workspace_max_x", "workspace_min_y", "workspace_max_y",
    "workspace_min_z", "workspace_max_z", "maximum_reach_radius",
    "place_roll", "place_pitch", "place_yaw", "arm_velocity_scale",
    "arm_acceleration_scale", "cartesian_step", "minimum_cartesian_fraction",
)


def load_parameters(path: Path) -> dict:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    try:
        return document["pick_cube_real_node"]["ros__parameters"]
    except (KeyError, TypeError) as exc:
        raise ValueError("YAML must contain pick_cube_real_node.ros__parameters") from exc


def derived_waypoints(parameters: dict) -> dict[str, tuple[float, float, float]]:
    grasp = tuple(float(parameters[f"grasp_{axis}"]) for axis in "xyz")
    approach = tuple(
        grasp[index] + float(parameters[f"approach_offset_{axis}"])
        for index, axis in enumerate("xyz")
    )
    pick_high = (
        grasp[0],
        grasp[1],
        grasp[2] + float(parameters["pick_lift_distance"]),
    )

    box_center = (
        float(parameters["box_x"]),
        float(parameters["box_y"]),
        float(parameters["pickup_surface_z"]) + float(parameters["box_size_z"]) / 2.0,
    )
    tcp_offset = tuple(grasp[index] - box_center[index] for index in range(3))
    placed_center = (
        float(parameters["place_x"]),
        float(parameters["place_y"]),
        float(parameters["place_surface_z"])
        + float(parameters["release_clearance"])
        + float(parameters["box_size_z"]) / 2.0,
    )
    release = tuple(placed_center[index] + tcp_offset[index] for index in range(3))
    place_high = (
        release[0],
        release[1],
        release[2] + float(parameters["transport_extra_clearance"]),
    )
    return {
        "pregrasp": approach,
        "grasp": grasp,
        "pick_high": pick_high,
        "place_high": place_high,
        "release": release,
    }


def validate(parameters: dict) -> tuple[list[str], list[str], dict]:
    errors: list[str] = []
    warnings: list[str] = []
    for name in REQUIRED_NUMBERS:
        try:
            value = float(parameters[name])
        except (KeyError, TypeError, ValueError):
            errors.append(f"{name} is missing or not numeric")
            continue
        if not math.isfinite(value):
            errors.append(f"{name} is not finite")

    if errors:
        return errors, warnings, {}

    positive = (
        "box_size_x", "box_size_y", "box_size_z", "box_grasp_width",
        "physical_gripper_max_opening", "gripper_open_half_width",
        "pick_lift_distance",
        "release_clearance", "transport_extra_clearance", "maximum_reach_radius",
    )
    for name in positive:
        if float(parameters[name]) <= 0.0:
            errors.append(f"{name} must be positive")

    if not 0.0 < float(parameters["box_mass_kg"]) <= 0.30:
        errors.append("box_mass_kg must be in (0, 0.30] kg for this procedure")
    clearance = float(parameters["minimum_insertion_clearance"])
    tight_fit = bool(parameters.get("flexible_carton_tight_fit", False))
    if not 0.0 <= clearance <= 0.005:
        errors.append("minimum_insertion_clearance must be in [0, 0.005] m")
    if clearance < 0.003 and not tight_fit:
        errors.append("clearance below 3 mm requires flexible_carton_tight_fit: true")
    if float(parameters["box_grasp_width"]) + clearance > float(
        parameters["physical_gripper_max_opening"]
    ):
        errors.append("carton grasp width plus configured clearance exceeds gripper opening")
    if not 0.0 < float(parameters["physical_gripper_max_opening"]) <= 0.070:
        errors.append("physical_gripper_max_opening must be in (0, 0.070] m")
    if float(parameters["box_grasp_width"]) + clearance > 2.0 * float(
        parameters["gripper_open_half_width"]
    ):
        errors.append("carton grasp width plus configured clearance exceeds commanded opening")
    if abs(
        float(parameters["box_grasp_width"])
        - float(parameters["box_size_x"])
    ) > 0.005:
        errors.append("box_grasp_width must match box_size_x for the configured finger axis")
    if not 0.0005 <= float(parameters["grip_compression"]) <= 0.003:
        errors.append("grip_compression must be in [0.0005, 0.003] m")
    if not 0.5 <= float(parameters["gripper_effort"]) <= 3.0:
        errors.append("gripper_effort must be in [0.5, 3.0]")
    if float(parameters["gripper_open_half_width"]) > 0.035:
        errors.append("gripper_open_half_width must not exceed 0.035 m")
    if not 0.0 < float(parameters["arm_velocity_scale"]) <= 0.03:
        errors.append("arm_velocity_scale must be in (0, 0.03]")
    if not 0.0 < float(parameters["arm_acceleration_scale"]) <= 0.005:
        errors.append("arm_acceleration_scale must be in (0, 0.005]")
    if not 0.0 < float(parameters["cartesian_step"]) <= 0.01:
        errors.append("cartesian_step must be in (0, 0.01]")
    if not 0.95 <= float(parameters["minimum_cartesian_fraction"]) <= 1.0:
        errors.append("minimum_cartesian_fraction must be in [0.95, 1.0]")
    if tight_fit and (
        float(parameters["gripper_effort"]) > 0.8
        or float(parameters["grip_compression"]) > 0.0015
        or float(parameters["arm_velocity_scale"]) > 0.02
        or float(parameters["cartesian_step"]) > 0.005
    ):
        errors.append(
            "tight-fit mode requires effort<=0.8, compression<=0.0015 m, "
            "arm velocity<=0.02 and Cartesian step<=0.005 m"
        )

    for prefix in ("grasp", "place"):
        roll = float(parameters[f"{prefix}_roll"])
        pitch = float(parameters[f"{prefix}_pitch"])
        tool_axis_z = math.cos(pitch) * math.cos(roll)
        finger_axis_z = math.cos(pitch) * math.sin(roll)
        tilt_from_down = math.degrees(
            math.acos(max(-1.0, min(1.0, -tool_axis_z)))
        )
        if tilt_from_down > 35.0:
            errors.append(
                f"{prefix} tool-axis tilt {tilt_from_down:.1f} deg exceeds 35 deg"
            )
        if abs(finger_axis_z) > 0.10:
            errors.append(
                f"{prefix} finger closing axis is not sufficiently horizontal"
            )
    if abs(float(parameters["approach_offset_x"])) > 1.0e-6 or abs(
        float(parameters["approach_offset_y"])
    ) > 1.0e-6:
        errors.append("top-down approach must keep x/y fixed")
    if abs(float(parameters["box_y"]) + 0.39) > 0.03:
        warnings.append("box_y differs by more than 3 cm from the supplied -0.39 m")
    if float(parameters["place_x"]) < 0.15:
        errors.append("place_x must be at least +0.15 m (front release zone)")

    waypoints = derived_waypoints(parameters)
    lower = tuple(float(parameters[f"workspace_min_{axis}"]) for axis in "xyz")
    upper = tuple(float(parameters[f"workspace_max_{axis}"]) for axis in "xyz")
    reach = float(parameters["maximum_reach_radius"])
    for label, point in waypoints.items():
        for index, axis in enumerate("xyz"):
            if not lower[index] <= point[index] <= upper[index]:
                errors.append(
                    f"{label}.{axis}={point[index]:.3f} outside "
                    f"[{lower[index]:.3f}, {upper[index]:.3f}]"
                )
        radius = math.hypot(point[0], point[1])
        if radius > reach:
            errors.append(f"{label} radius {radius:.3f} exceeds {reach:.3f} m")

    carton_top = float(parameters["pickup_surface_z"]) + float(parameters["box_size_z"])
    pinch_depth = carton_top - float(parameters["grasp_z"])
    if not 0.01 <= pinch_depth <= 0.05:
        errors.append("grasp_z must pinch the upper side walls 1-5 cm below carton top")
    if not bool(parameters.get("measurements_confirmed", False)):
        warnings.append("measurements_confirmed is false; physical launch remains blocked")
    if clearance < 0.003:
        warnings.append(
            "flexible-carton tight-fit mode has less than 3 mm insertion clearance; "
            "run pick_test first and stop if either finger catches an edge"
        )
    return errors, warnings, waypoints


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("config", type=Path, help="path to pick_cube_real.yaml")
    arguments = parser.parse_args()
    try:
        parameters = load_parameters(arguments.config)
        errors, warnings, waypoints = validate(parameters)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2

    print("Derived TCP waypoints in base_link (metres):")
    for name, point in waypoints.items():
        print(f"  {name:10s}: x={point[0]: .4f} y={point[1]: .4f} z={point[2]: .4f}")
    for warning in warnings:
        print(f"WARNING: {warning}")
    if errors:
        for error in errors:
            print(f"ERROR: {error}", file=sys.stderr)
        print("FAIL")
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
