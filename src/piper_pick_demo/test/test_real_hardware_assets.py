"""Offline invariants for the guarded physical PiPER experiment files."""

import ast
import importlib.util
from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = PACKAGE_ROOT.parents[1]


def _read(relative_path):
    return (PACKAGE_ROOT / relative_path).read_text(encoding="utf-8")


def test_real_launch_files_are_valid_python():
    for relative_path in (
        "launch/piper_real_system.launch.py",
        "launch/takeaway_bag_pick_real.launch.py",
    ):
        ast.parse(_read(relative_path), filename=relative_path)


def test_chinese_physical_runbook_contains_staged_and_shutdown_commands():
    guide = _read("REAL_HARDWARE_ZH.md")
    assert "MOVE_REAL_PIPER_PICK_TEST" in guide
    assert "MOVE_REAL_PIPER_FULL_PICK_PLACE" in guide
    assert "set_execution_enabled" in guide
    assert "yield_command_output" in guide
    assert "command_topic:=/joint_commands" in guide


def test_real_system_uses_feedback_bridge_without_mock_control():
    source = _read("launch/piper_real_system.launch.py")
    assert '"auto_enable": False' in source
    assert '("joint_ctrl_single", "/joint_commands")' in source
    assert 'executable="piper_real_trajectory_bridge"' in source
    assert "_reject_existing_piper_driver" in source
    assert '"piper_single_ctrl" in command' in source
    assert "ros2_control_node" not in source
    assert "GenericSystem" in source  # explanatory docstring only
    assert "demo.launch.py" not in source


def test_existing_driver_preflight_detects_a_process(tmp_path):
    launch_path = PACKAGE_ROOT / "launch/piper_real_system.launch.py"
    spec = importlib.util.spec_from_file_location("piper_real_system", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    process = tmp_path / "7312"
    process.mkdir()
    (process / "cmdline").write_bytes(
        b"/workspace/install/piper/lib/piper/piper_single_ctrl\0--ros-args\0"
    )
    (tmp_path / "self").mkdir()

    matches = module._find_existing_piper_drivers(tmp_path)
    assert len(matches) == 1
    assert "pid=7312" in matches[0]
    assert "piper_single_ctrl" in matches[0]


def test_real_task_has_no_gazebo_actions_and_requires_acknowledgement():
    source = _read("launch/takeaway_bag_pick_real.launch.py")
    assert "gazebo_ros" not in source
    assert "spawn_entity" not in source
    assert "delete_entity" not in source
    assert "MOVE_REAL_PIPER_PICK_TEST" in source
    assert "MOVE_REAL_PIPER_FULL_PICK_PLACE" in source
    assert 'stage not in {"pick_lift_return", "full"}' in source


def test_real_config_is_physical_slow_and_has_no_virtual_grasp_lock():
    config = yaml.safe_load(
        _read("config/takeaway_bag_pick_real.yaml")
    )["pick_takeaway_bag"]["ros__parameters"]
    assert config["use_sim_time"] is False
    assert config["gripper_force_backend"] == "piper_joint_command"
    assert config["use_gazebo_grasp_lock"] is False
    assert config["return_to_grasp_before_release"] is True
    assert config["retreat_after_pick_only"] is True
    assert 0.0 < config["arm_velocity_scaling_factor"] <= 0.03
    assert 0.0 < config["carry_velocity_scaling_factor"] <= 0.02
    assert config["lift_target_bag_ground_z"] == 0.05
    assert 0.5 <= config["gripper_force"] <= 3.0
    assert config["place_retreat_distance"] == 0.03
    assert config["zero_named_target"] == "safe_park"


def test_safe_park_matches_safe_disable_target():
    srdf = (
        REPOSITORY_ROOT
        / "src/piper_moveit/piper_with_gripper_moveit/config/piper.srdf"
    ).read_text(encoding="utf-8")
    assert '<group_state name="safe_park" group="arm">' in srdf
    assert '<joint name="joint2" value="0.10"/>' in srdf
    assert '<joint name="joint3" value="-0.10"/>' in srdf
    assert '<joint name="joint5" value="0.35"/>' in srdf


def test_real_pick_failure_preserves_hold_and_pick_stage_lowers_first():
    source = _read("src/pick_by_xyz.cpp")
    assert "Preserving the latched PiPER gripper hold" in source
    assert "return_to_grasp_before_release" in source
    assert "retreat_after_pick_only" in source
    assert "force_manager.stopEffort(return_code == 0)" in source


def test_bridge_blocks_gripper_goals_while_hold_is_latched():
    source = (
        REPOSITORY_ROOT / "src/piper/piper/real_trajectory_bridge.py"
    ).read_text(encoding="utf-8")
    assert "group == 'gripper' and self._gripper_hold_enabled" in source
    assert "the gripper was NOT opened" in source
