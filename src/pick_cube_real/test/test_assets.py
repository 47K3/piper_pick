"""Offline invariants for the physical carton package."""

import ast
import importlib.util
from pathlib import Path

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = ROOT.parent


def read(relative):
    return (ROOT / relative).read_text(encoding="utf-8")


def load_checker():
    path = ROOT / "scripts/check_config.py"
    spec = importlib.util.spec_from_file_location("check_config", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_task_launch():
    path = ROOT / "launch/pick_cube_real.launch.py"
    spec = importlib.util.spec_from_file_location(
        "pick_cube_real_launch", path
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_launch_files_parse_and_real_system_has_two_gates():
    for relative in (
        "launch/real_system.launch.py",
        "launch/pick_cube_real.launch.py",
    ):
        ast.parse(read(relative), filename=relative)
    task = read("launch/pick_cube_real.launch.py")
    assert "measurements_confirmed" in task
    assert "MOVE_REAL_CARTON_PICK_TEST" in task
    assert "MOVE_REAL_CARTON_GRASP_TEST" in task
    assert "MOVE_REAL_CARTON_PICK_PLACE_REVERSE" in task


def test_real_system_never_auto_enables_or_starts_mock_hardware():
    source = read("launch/real_system.launch.py")
    assert '"auto_enable": False' in source
    assert '("joint_ctrl_single", "/joint_commands")' in source
    assert 'executable="piper_real_trajectory_bridge"' in source
    assert "_reject_second_driver" in source
    assert "ros2_control_node" not in source
    assert "demo.launch.py" not in source


def test_measured_carton_config_uses_74mm_box_and_measured_gap_calibration():
    parameters = yaml.safe_load(read("config/pick_cube_real.yaml"))[
        "pick_cube_real_node"
    ]["ros__parameters"]
    assert parameters["measurements_confirmed"] is True
    assert parameters["execute_motion"] is False
    assert parameters["gripper_gap_calibration_confirmed"] is True
    assert parameters["grasp_test_completed"] is False
    assert parameters["pick_test_completed"] is False
    assert parameters["box_y"] == -0.39
    assert parameters["place_x"] > 0.0
    assert parameters["arm_velocity_scale"] <= 0.02
    assert parameters["arm_acceleration_scale"] <= 0.002
    assert parameters["release_clearance"] <= 0.03
    assert parameters["box_mass_kg"] <= 0.30
    assert parameters["box_size_x"] == 0.074
    assert parameters["box_size_y"] == 0.11
    assert parameters["box_size_z"] == 0.14
    assert parameters["box_grasp_width"] == 0.074
    assert parameters["physical_gripper_max_opening"] == 0.080
    assert parameters["gripper_open_half_width"] == 0.040
    assert parameters["flexible_carton_tight_fit"] is False
    assert parameters["minimum_insertion_clearance"] == 0.005
    assert parameters["gripper_calibration_measured_gap_1"] == 0.043
    assert parameters["gripper_calibration_measured_gap_2"] == 0.088


def test_measured_geometry_passes_but_lifting_stages_remain_locked():
    checker = load_checker()
    parameters = checker.load_parameters(ROOT / "config/pick_cube_real.yaml")
    errors, warnings, waypoints = checker.validate(parameters)
    assert errors == []
    assert not any(
        "gripper_gap_calibration_confirmed" in warning for warning in warnings
    )
    assert any("grasp_test_completed" in warning for warning in warnings)
    assert waypoints["grasp"][1] == -0.39
    assert waypoints["release"][0] > 0.0
    assert waypoints["pick_high"][2] == 0.16
    assert waypoints["place_high"][2] == 0.18


def test_gap_calibration_includes_mechanical_offset():
    checker = load_checker()
    parameters = checker.load_parameters(ROOT / "config/pick_cube_real.yaml")
    parameters["gripper_calibration_measured_gap_1"] = 0.050
    parameters["gripper_calibration_measured_gap_2"] = 0.090
    slope, offset = checker.gripper_calibration(parameters)
    assert slope == pytest.approx(2.0)
    assert offset == pytest.approx(0.010)
    desired_gap = (
        parameters["box_grasp_width"]
        - 2.0 * parameters["grip_compression"]
    )
    hold_half_width = (desired_gap - offset) / slope
    assert hold_half_width == pytest.approx(0.031)


def test_physical_launch_rejects_placeholder_calibration():
    launch_module = load_task_launch()
    checker = load_checker()
    parameters = checker.load_parameters(ROOT / "config/pick_cube_real.yaml")
    parameters["gripper_gap_calibration_confirmed"] = False
    with pytest.raises(
        RuntimeError, match="replace both gripper measured-gap"
    ):
        launch_module._validate_physical_config(parameters)


def test_physical_launch_accepts_confirmed_offset_calibration():
    launch_module = load_task_launch()
    checker = load_checker()
    parameters = checker.load_parameters(ROOT / "config/pick_cube_real.yaml")
    parameters["gripper_gap_calibration_confirmed"] = True
    parameters["gripper_calibration_measured_gap_1"] = 0.050
    parameters["gripper_calibration_measured_gap_2"] = 0.090
    launch_module._validate_physical_config(parameters)


def test_real_description_has_80mm_symmetric_mimic_gripper():
    description = (
        SRC_ROOT / "piper_description/urdf/piper_description.xacro"
    ).read_text(encoding="utf-8")
    assert 'upper="0.04"' in description
    assert 'lower="-0.04"' in description
    assert 'joint="joint7"' in description
    assert 'multiplier="-1"' in description


def test_moveit_watchdog_outlasts_bridge_feedback_settle_timeout():
    controllers = yaml.safe_load(
        (
            SRC_ROOT
            / "piper_moveit/piper_with_gripper_moveit/config/"
            "moveit_controllers.yaml"
        ).read_text(encoding="utf-8")
    )
    execution = controllers["trajectory_execution"]
    assert execution["allowed_goal_duration_margin"] >= 6.0
    assert execution["allowed_execution_duration_scaling"] >= 1.2
    assert execution["allowed_start_tolerance"] <= 0.01


def test_source_preserves_hold_on_failure_and_reverses_all_waypoints():
    source = read("src/pick_cube_real_node.cpp")
    assert "GRIPPER HOLD REMAINS LATCHED" in source
    assert "release_gripper_hold" in source
    assert "inverse 1/4 exact stored release -> place_high" in source
    assert "inverse 2/4 exact stored place_high -> pick_high" in source
    assert "reverseTrajectory" in source
    assert "inverse 3/4 exact stored pick_high -> original grasp" in source
    assert "inverse 4/4 exact stored grasp -> pregrasp" in source
    assert "minimum_cartesian_fraction" in source
    assert "tilt_from_down_degrees <= 35.0" in source
    assert "place_tilt_from_down_degrees <= 35.0" in source
    assert (
        "box_grasp_width + insertion_clearance <= calibrated_open_gap"
        in source
    )
    assert "NO VERIFIED CARTON CONTACT" in source
    assert "minimum_contact_stall_gap" in source
    assert "VERIFIED LOW-FORCE CARTON CONTACT" in source
    assert "minimum_force_close_travel_half_width" in source
    assert "maximum_contact_settle_motion" in source
    assert "FLEXIBLE CARTON TIGHT-FIT MODE" in source
    assert "gripper_effort <= 0.8" in source
    assert "grip_compression <= 0.0015" in source


def test_force_limited_grasp_uses_minimum_force_and_slow_hold_speed():
    parameters = load_checker().load_parameters(
        ROOT / "config/pick_cube_real.yaml"
    )
    assert parameters["force_limited_grasp"] is True
    assert parameters["force_close_target_half_width"] == 0.0
    assert parameters["gripper_effort"] == 0.5
    launch = read("launch/real_system.launch.py")
    assert '"gripper_hold_speed_percent": 1.0' in launch


def test_checker_rejects_non_top_down_orientation():
    checker = load_checker()
    parameters = checker.load_parameters(ROOT / "config/pick_cube_real.yaml")
    parameters["box_size_x"] = 0.05
    parameters["box_grasp_width"] = 0.05
    parameters["grasp_roll"] = 0.0
    errors, _, _ = checker.validate(parameters)
    assert any("grasp tool-axis tilt" in error for error in errors)


def test_runbook_contains_preview_recovery_and_shutdown_steps():
    guide = read("README_ZH.md")
    assert "stage:=preview" in guide
    assert "stage:=grasp_test" in guide
    assert "stage:=pick_test" in guide
    assert "stage:=full" in guide
    assert "release_gripper_hold" in guide
    assert "confirmation:=DISABLE_REAL_PIPER" in guide
    assert "不会做高速抛掷" in guide
