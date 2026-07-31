"""Offline invariants for the physical carton package."""

import ast
import importlib.util
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def read(relative):
    return (ROOT / relative).read_text(encoding="utf-8")


def load_checker():
    path = ROOT / "scripts/check_config.py"
    spec = importlib.util.spec_from_file_location("check_config", path)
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
    assert "MOVE_REAL_CARTON_PICK_PLACE_REVERSE" in task


def test_real_system_never_auto_enables_or_starts_mock_hardware():
    source = read("launch/real_system.launch.py")
    assert '"auto_enable": False' in source
    assert '("joint_ctrl_single", "/joint_commands")' in source
    assert 'executable="piper_real_trajectory_bridge"' in source
    assert "_reject_second_driver" in source
    assert "ros2_control_node" not in source
    assert "demo.launch.py" not in source


def test_measured_carton_config_is_locked_slow_and_uses_supplied_y():
    parameters = yaml.safe_load(read("config/pick_cube_real.yaml"))[
        "pick_cube_real_node"
    ]["ros__parameters"]
    assert parameters["measurements_confirmed"] is False
    assert parameters["execute_motion"] is False
    assert parameters["box_y"] == -0.39
    assert parameters["place_x"] > 0.0
    assert parameters["arm_velocity_scale"] <= 0.02
    assert parameters["arm_acceleration_scale"] <= 0.002
    assert parameters["release_clearance"] <= 0.03
    assert parameters["box_mass_kg"] <= 0.30
    assert parameters["box_size_x"] == 0.07
    assert parameters["box_size_y"] == 0.11
    assert parameters["box_size_z"] == 0.14
    assert parameters["box_grasp_width"] == parameters[
        "physical_gripper_max_opening"
    ]
    assert parameters["flexible_carton_tight_fit"] is True
    assert parameters["minimum_insertion_clearance"] == 0.0


def test_measured_tight_fit_geometry_passes_but_physical_motion_is_locked():
    checker = load_checker()
    parameters = checker.load_parameters(ROOT / "config/pick_cube_real.yaml")
    errors, warnings, waypoints = checker.validate(parameters)
    assert errors == []
    assert any("measurements_confirmed" in warning for warning in warnings)
    assert any("tight-fit" in warning for warning in warnings)
    assert waypoints["grasp"][1] == -0.39
    assert waypoints["release"][0] > 0.0
    assert waypoints["pick_high"][2] == 0.16
    assert waypoints["place_high"][2] == 0.18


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
    assert "box_grasp_width + insertion_clearance <= physical_gripper_opening" in source
    assert "box_grasp_width + insertion_clearance <= 2.0 * gripper_open" in source
    assert "FLEXIBLE CARTON TIGHT-FIT MODE" in source
    assert "gripper_effort <= 0.8" in source
    assert "grip_compression <= 0.0015" in source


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
    assert "stage:=pick_test" in guide
    assert "stage:=full" in guide
    assert "release_gripper_hold" in guide
    assert "yield_command_output" in guide
    assert "不会做高速抛掷" in guide
