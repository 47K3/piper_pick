"""Offline invariants for the guarded physical PiPER experiment files."""

import ast
import importlib.util
from pathlib import Path
from xml.etree import ElementTree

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
    assert '"move_group_real.launch.py"' in source
    assert '"move_group.launch.py"' in source
    assert 'UnlessCondition(use_sim_joint_limits)' in source
    assert 'IfCondition(use_sim_joint_limits)' in source
    assert '"use_sim_joint_limits",' in source


def test_real_moveit_planning_limits_match_guarded_bridge():
    limits_path = (
        REPOSITORY_ROOT
        / "src/piper_moveit/piper_with_gripper_moveit/config/"
        "joint_limits_real.yaml"
    )
    limits = yaml.safe_load(
        limits_path.read_text(encoding="utf-8")
    )["joint_limits"]
    expected = {
        "joint1": (-2.6179, 2.6179),
        "joint2": (0.0, 3.14),
        "joint3": (-2.967, 0.0),
        "joint4": (-1.745, 1.745),
        "joint5": (-1.22, 1.22),
        "joint6": (-2.09439, 2.09439),
        "joint7": (0.0, 0.04),
    }
    assert {
        name: (values["min_position"], values["max_position"])
        for name, values in limits.items()
    } == expected

    bridge_source = (
        REPOSITORY_ROOT / "src/piper/piper/real_trajectory_bridge.py"
    ).read_text(encoding="utf-8")
    for name, (lower, upper) in expected.items():
        assert repr(name) in bridge_source
        assert str(lower) in bridge_source
        assert str(upper) in bridge_source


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
    assert config["move_to_named_pregrasp"] is False
    assert config["pregrasp_joint2_offset"] == -0.10
    assert config["pregrasp_joint5_offset"] == 0.10
    assert abs(
        config["pregrasp_joint2_offset"] +
        config["pregrasp_joint5_offset"]
    ) < 1.0e-9


def test_real_pregrasp_joint_offsets_leave_hardware_limit_margin():
    config = yaml.safe_load(
        _read("config/takeaway_bag_pick_real.yaml")
    )["pick_takeaway_bag"]["ros__parameters"]
    srdf = (
        REPOSITORY_ROOT
        / "src/piper_moveit/piper_with_gripper_moveit/config/piper.srdf"
    ).read_text(encoding="utf-8")
    root = ElementTree.fromstring(srdf)
    state = root.find(
        "./group_state[@name='takeaway_bag_pregrasp'][@group='arm']"
    )
    assert state is not None
    values = {
        joint.get("name"): float(joint.get("value"))
        for joint in state.findall("joint")
    }
    adjusted_joint2 = values["joint2"] + config["pregrasp_joint2_offset"]
    adjusted_joint5 = values["joint5"] + config["pregrasp_joint5_offset"]
    assert 0.10 < adjusted_joint2 < 3.04
    assert -1.12 < adjusted_joint5 < 1.12


def test_go2_radar_matches_reference_frame_without_invented_geometry():
    for relative_path in (
        "src/go2_description/urdf/go2_description.urdf",
        "src/go2_description/urdf/go2_description_static.urdf",
    ):
        root = ElementTree.parse(REPOSITORY_ROOT / relative_path).getroot()
        radar_joint = root.find("./joint[@name='radar_joint']")
        assert radar_joint is not None
        assert radar_joint.find("parent").get("link") == "base_link"
        assert radar_joint.find("child").get("link") == "radar_link"
        assert radar_joint.find("origin").get("xyz") == "0.28945 0 -0.046825"
        assert radar_joint.find("origin").get("rpy") == "0 2.8782 0"
        radar = root.find("./link[@name='radar_link']")
        assert radar is not None
        assert list(radar) == []


def test_gazebo_wrist_camera_uses_calibrated_d435_model():
    description_path = (
        REPOSITORY_ROOT
        / "src/piper_description/urdf/piper_description_gazebo.xacro"
    )
    root = ElementTree.parse(description_path).getroot()
    xacro_namespace = "{http://ros.org/wiki/xacro}"
    args = {
        item.get("name"): item.get("default")
        for item in root.findall(f"{xacro_namespace}arg")
    }
    assert args["camera_xyz"] == (
        "-0.095132495458 0.012920259279 0.054793960284"
    )
    assert args["camera_rpy"] == (
        "-0.097436792138 -1.155455839233 0.130269924544"
    )
    camera_joint = root.find("./joint[@name='camera_mount_joint']")
    assert camera_joint.find("parent").get("link") == "link6"
    assert camera_joint.find("child").get("link") == "camera_link"
    assert camera_joint.find("origin").get("xyz") == "$(arg camera_xyz)"
    assert camera_joint.find("origin").get("rpy") == "$(arg camera_rpy)"

    camera = root.find("./link[@name='camera_link']")
    assert camera.find("visual") is not None
    assert camera.find("collision") is not None
    assert camera.find("inertial/mass").get("value") == "0.072"
    camera_inertia = root.find("./link[@name='camera_link']/inertial/inertia")
    assert camera_inertia.get("ixx") == "5.235e-5"
    assert camera_inertia.get("iyy") == "7.5e-6"
    assert camera_inertia.get("izz") == "5.235e-5"

    optical_joint = root.find("./joint[@name='camera_optical_joint']")
    assert optical_joint.find("parent").get("link") == "camera_link"
    assert optical_joint.find("child").get("link") == "camera_color_optical_frame"
    optical_origin = optical_joint.find("origin")
    assert optical_origin.get("xyz") == "0.0125 0 0"
    assert optical_origin.get("rpy") == "-1.5707963 0 -1.5707963"
    assert root.find("./link[@name='camera_color_optical_frame']") is not None

    # The reference keeps both sensors out of the Piper-only MoveIt model.
    moveit_root = ElementTree.parse(
        REPOSITORY_ROOT / "src/piper_description/urdf/piper_description.xacro"
    ).getroot()
    assert moveit_root.find("./link[@name='camera_link']") is None
    assert moveit_root.find("./link[@name='radar_link']") is None


def test_real_launch_uses_calibrated_wrist_camera_static_transform():
    source = _read("launch/piper_real_system.launch.py")
    assert 'name="piper_wrist_to_camera"' in source
    assert '"link6",\n            "camera_link"' in source
    for name, value in {
        "camera_x": "-0.095132495458",
        "camera_y": "0.012920259279",
        "camera_z": "0.054793960284",
        "camera_qx": "-0.005204711301",
        "camera_qy": "-0.546972678233",
        "camera_qz": "0.027921389254",
        "camera_qw": "0.836668510384",
    }.items():
        assert (
            f'DeclareLaunchArgument("{name}", default_value="{value}")'
            in source
        )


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
    assert "pregrasp_joint2_offset" in source
    assert "pregrasp_joint5_offset" in source
    assert "pregrasp_joint_offsets" in source
    assert "if (move_to_named_pregrasp)" in source
    assert '"approach directly from the current arm state."' in source


def test_perception_can_derive_variable_pickup_platform_height():
    source = _read("src/pick_by_xyz.cpp")
    config = yaml.safe_load(_read("config/takeaway_bag_pick_real.yaml"))[
        "pick_takeaway_bag"
    ]["ros__parameters"]
    assert "derive_pickup_platform_z_from_perception" in source
    assert "platform.z = bag_ground_z - platform.size_z / 2.0" in source
    assert "lift_target_bag_ground_z =" in source
    assert "bag_ground_z + perception_lift_height" in source
    assert "lift_pitch_offset" in source
    assert "Cartesian lift was incomplete" in source
    assert "compute_ik_client" in source
    assert config["lift_pitch_offset"] == -0.10


def test_bridge_blocks_gripper_goals_while_hold_is_latched():
    source = (
        REPOSITORY_ROOT / "src/piper/piper/real_trajectory_bridge.py"
    ).read_text(encoding="utf-8")
    assert "group == 'gripper' and self._gripper_hold_enabled" in source
    assert "the gripper was NOT opened" in source
