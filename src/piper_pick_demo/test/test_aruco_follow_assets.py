"""Offline safety invariants for eye-in-hand ArUco following assets."""

import ast
from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def _read(relative_path):
    return (PACKAGE_ROOT / relative_path).read_text(encoding="utf-8")


def test_follow_launch_is_valid_and_defaults_to_dry_run():
    source = _read("launch/piper_aruco_follow.launch.py")
    ast.parse(source, filename="piper_aruco_follow.launch.py")
    assert "DeclareLaunchArgument('dry_run', default_value='true')" in source
    table_default = "DeclareLaunchArgument('add_table', default_value='false')"
    assert table_default in source
    assert "piper_servo_safety_bridge" in source
    assert "aruco_visual_follower" in source
    assert "piper_camera_collision_model" in source
    assert "dry_run = LaunchConfiguration('dry_run')" in source


def test_follower_defaults_are_slow_and_fail_closed():
    config = yaml.safe_load(_read("config/aruco_follow.yaml"))
    follower = config["aruco_visual_follower"]["ros__parameters"]
    assert follower["pose_topic"] == "/aruco_single/pose"
    assert follower["camera_frame"] == "camera_color_optical_frame"
    assert follower["command_frame"] == "tcp_link"
    assert follower["desired_distance"] == 0.30
    assert follower["deadband"] >= 0.012
    assert follower["max_linear_speed"] <= 0.01
    assert follower["marker_timeout"] <= 0.20
    assert follower["stable_frames_before_move"] >= 15

    bridge = config["piper_servo_safety_bridge"]["ros__parameters"]
    assert bridge["dry_run"] is True
    assert bridge["speed_percent"] <= 1.0
    assert bridge["maximum_command_step"] <= 0.003
    assert bridge["maximum_tracking_error"] <= 0.05


def test_camera_collision_uses_handeye_result_and_table_is_opt_in():
    config = yaml.safe_load(_read("config/aruco_follow.yaml"))
    camera = config["piper_camera_collision_model"]["ros__parameters"]
    assert camera["parent_link"] == "link6"
    assert camera["add_table"] is False
    assert camera["camera_size_x"] >= 0.04
    assert camera["camera_size_y"] >= 0.10
    assert camera["camera_size_z"] >= 0.04
    assert camera["camera_x"] == -0.095132495458
    assert camera["camera_y"] == 0.012920259279
    assert camera["camera_z"] == 0.054793960284


def test_servo_output_is_isolated_from_vendor_command_topic():
    servo = yaml.safe_load(_read("config/piper_servo.yaml"))
    assert servo["command_out_topic"] == "/piper_servo/joint_trajectory"
    assert servo["command_out_type"] == "trajectory_msgs/JointTrajectory"
    assert servo["publish_joint_positions"] is True
    assert servo["publish_joint_velocities"] is False
    assert servo["check_collisions"] is True


def test_runbook_documents_lock_and_handover_order():
    guide = _read("REAL_HARDWARE_ZH.md")
    assert "piper_aruco_follow.launch.py" in guide
    assert "/servo_node/start_servo" in guide
    assert "/piper_servo_safety_bridge/set_execution_enabled" in guide
    assert "/aruco_visual_follower/set_tracking_enabled" in guide
    assert "dry_run:=true" in guide
    assert "yield_command_output" in guide
