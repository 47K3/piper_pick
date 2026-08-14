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
    assert '"bag_yaw", default_value="-1.57079632679"' in source
    assert (
        '"perception_pose_semantics", default_value="handle_apex"'
        in source
    )
    assert '"bag_origin", "handle_center", "handle_apex"' in source


def test_real_config_is_physical_slow_and_has_no_virtual_grasp_lock():
    global_config = yaml.safe_load(
        _read("config/takeaway_bag_pick_real.yaml")
    )
    config = global_config["pick_takeaway_bag"]["ros__parameters"]
    assert config["use_sim_time"] is False
    assert config["gripper_force_backend"] == "piper_joint_command"
    assert config["use_gazebo_grasp_lock"] is False
    assert config["return_to_grasp_before_release"] is True
    assert config["retreat_after_pick_only"] is False
    assert 0.0 < config["arm_velocity_scaling_factor"] <= 0.045
    assert 0.0 < config["carry_velocity_scaling_factor"] <= 0.03
    assert config["arm_acceleration_scaling_factor"] <= 0.0075
    assert config["lift_velocity_scaling_factor"] <= 0.03
    assert config["lift_acceleration_scaling_factor"] <= 0.003
    assert config["lift_target_bag_ground_z"] == 0.05
    assert 0.5 <= config["gripper_force"] <= 3.0
    assert config["place_retreat_distance"] == 0.05
    assert config["zero_named_target"] == "safe_park"
    assert config["move_to_named_pregrasp"] is False
    assert config["pregrasp_joint2_offset"] == -0.10
    assert config["pregrasp_joint5_offset"] == 0.10
    assert config["perception_pose_semantics"] == "handle_apex"
    assert config["workspace_min_z"] == -0.35
    assert config["derive_pickup_platform_z_from_perception"] is True
    assert config["grasp_pitch"] == 1.50
    assert config["reference_bag_yaw"] == -1.57079632679
    assert config["grasp_target_semantics"] == "aruco_relative_tcp"
    assert config["aruco_marker_to_handle_quaternion"] == [
        0.7071067812, 0.0, 0.0, 0.7071067812
    ]
    assert config["aruco_tcp_offset_from_handle_xyz"] == [
        0.0, 0.010, 0.0155
    ]
    assert config["approach_distance"] == 0.0
    assert config["inner_finger_gap_bias"] == 0.005
    assert config["supervised_insertion"] is False
    assert config["supervised_close_confirmation"] is False
    assert config["autonomous_cartesian_insertion_enabled"] is False
    assert config["alignment_only_grasp"] is False
    assert config["direct_grasp_without_cartesian_alignment"] is True
    assert config["use_adaptive_insertion_depth"] is False
    assert config["adaptive_insertion_depth_topic"] == (
        "/piper_active_observation/insertion_depth"
    )
    assert "adaptive_minimum_insertion_depths" not in config
    assert config["minimum_grasp_insertion_depth"] == 0.0
    assert config["insertion_fallback_step"] == 0.002
    assert config["cartesian_insertion_required_fraction"] == 1.0
    assert config["hold_after_lift_seconds"] == 10.0
    assert config["attach_moveit_object"] is False
    pick_input = global_config["takeaway_pick_input"]["ros__parameters"]
    assert pick_input["workspace_min"] == [-0.55, -0.55, -0.35]
    assert pick_input["workspace_max"] == [0.90, 0.55, 0.65]
    observer = global_config[
        "piper_active_observation"
    ]["ros__parameters"]
    startup = global_config[
        "piper_startup_safe_park"
    ]["ros__parameters"]
    assert startup["safe_park_joints"] == [
        0.0, 0.10, -0.10, 0.0, 0.35, 0.0
    ]
    assert startup["velocity_scaling_factor"] <= 0.03
    assert startup["acceleration_scaling_factor"] <= 0.005
    assert observer["velocity_scaling_factor"] == 0.045
    assert observer["acceleration_scaling_factor"] == 0.0075
    assert observer["return_to_safe_park_on_found"] is False
    assert observer["insertion_depth_topic"] == (
        config["adaptive_insertion_depth_topic"]
    )
    assert "waypoint_insertion_depths" not in observer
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


def test_planar_carry_policy_uses_positive_joint6_compact_reference():
    global_config = yaml.safe_load(
        _read("config/takeaway_bag_pick_real.yaml")
    )
    config = global_config[
        "takeaway_transport_stabilizer"
    ]["ros__parameters"]
    expected = [
        0.014897176,
        0.300909000,
        -0.670181036,
        0.000000000,
        0.200658332,
        1.569715784,
    ]
    assert config["carry_pose_named_target"] == "takeaway_bag_carry"
    assert config["carry_pose_joints"] == expected
    pick = global_config["pick_takeaway_bag"]["ros__parameters"]
    assert pick["preset_carry_after_grasp"] is True
    assert pick["dynamic_carry_target_selection"] is True
    assert pick["direct_carry_after_grasp"] is False
    assert "preserve_grasp_wrist_during_direct_carry" not in pick
    assert pick["carry_pose_joints"] == expected
    assert pick["max_carry_wrist_rotation"] == 0.75
    assert pick["dynamic_carry_orientation_tilt_range"] == 0.60
    assert pick["dynamic_carry_orientation_tilt_step"] == 0.15
    assert pick["dynamic_carry_joint6_target"] == 1.57079632679
    assert pick["dynamic_carry_joint6_target_tolerance"] == 0.15
    assert pick["dynamic_carry_max_abs_tcp_y"] == 0.04
    assert pick["dynamic_carry_ik_timeout"] == 0.25
    assert pick["dynamic_carry_min_joint_limit_margin"] == 0.10
    assert pick["dynamic_carry_max_total_joint_motion"] == 5.25
    assert pick["dynamic_carry_max_joint6_delta"] == 0.95
    assert pick["dynamic_carry_max_joint6_velocity"] == 0.10
    assert pick["dynamic_carry_max_joint6_acceleration"] == 0.65
    assert pick["dynamic_carry_max_tcp_radius"] == 0.23
    assert pick["dynamic_carry_min_tcp_z"] == 0.40
    assert pick["dynamic_carry_max_tcp_z"] == 0.46
    assert pick["dynamic_carry_settle_seconds"] == 1.0
    assert pick["preset_carry_max_orientation_deviation"] == 0.30
    assert pick["preset_carry_allow_vertical_axis_rotation"] is True
    assert pick["preset_carry_max_vertical_tilt"] == 0.30
    assert pick["direct_carry_retract_distance"] == 0.16
    assert pick["direct_carry_target_tcp_z"] == 0.50
    assert pick["direct_carry_cartesian_required_fraction"] == 1.0
    assert pick["direct_carry_max_orientation_deviation"] <= 0.05
    assert pick["direct_carry_max_vertical_tilt"] <= 0.10

    srdf_path = (
        REPOSITORY_ROOT
        / "src/piper_moveit/piper_with_gripper_moveit/config/piper.srdf"
    )
    root = ElementTree.parse(srdf_path).getroot()
    state = root.find(
        "./group_state[@name='takeaway_bag_carry'][@group='arm']"
    )
    assert state is not None
    values = {
        joint.get("name"): float(joint.get("value"))
        for joint in state.findall("joint")
    }
    assert [values[f"joint{index}"] for index in range(1, 7)] == expected

    physical_limits = [
        (-2.6179, 2.6179),
        (0.0, 3.14),
        (-2.967, 0.0),
        (-1.745, 1.745),
        (-1.22, 1.22),
        (-2.09439, 2.09439),
    ]
    assert all(
        lower < value < upper
        for value, (lower, upper) in zip(expected, physical_limits)
    )

    source = _read("src/pick_by_xyz.cpp")
    assert '"direct_carry_after_grasp"' in source
    assert '"preset_carry_after_grasp"' in source
    assert '"dynamic_carry_target_selection"' in source
    assert '"carry_pose_joints"' in source
    assert '"preset_carry_allow_vertical_axis_rotation"' in source
    assert "allow_vertical_axis_rotation" in source
    assert "!allow_vertical_axis_rotation" in source
    assert "Preplanning the collision-checked taught carry target" in source
    assert "Preset carry motion failed after closure" in source
    assert '"direct_carry_retract_distance"' in source
    assert '"direct_carry_target_tcp_z"' in source
    assert '"direct_carry_cartesian_required_fraction"' in source
    assert '"direct_carry_max_orientation_deviation"' in source
    assert '"direct_carry_max_vertical_tilt"' in source
    assert "planCartesian" in source
    assert "trajectoryPreservesVerticalGripper" in source
    assert "planDynamicPlanarCarry" in source
    assert "evaluateCarryTrajectory" in source
    assert "No dynamic +pi/2-wrist planar carry candidate" in source
    assert "base XOZ plane" in source
    assert "gripper verticality is intentionally not a carry constraint" in source
    assert "endpoint_tcp_y" in source
    assert "joint6_target_error" in source
    assert "before a separate mobile-base" in source
    assert "safety controller may consider walking" in source
    assert '"~/carry_status"' in source
    assert '"ARM_CARRY_READY"' in source
    assert "requires_independent_mobile_base_safety_interlock" in source
    assert "captured grasp quaternion is fixed" in source
    assert "same vertical TCP orientation" in source
    assert "Direct carry motion failed after closure" in source
    assert "the latched gripper hold and stopping the task" in source
    assert "transform.rotation()(2, 1)" in source


def test_post_carry_platform_place_is_calibration_blocked_and_hold_safe():
    config = yaml.safe_load(
        _read("config/takeaway_bag_pick_real.yaml")
    )["pick_takeaway_bag"]["ros__parameters"]
    source = _read("src/pick_by_xyz.cpp")
    cmake = _read("CMakeLists.txt")

    assert config["perception_guided_place_after_carry"] is False
    assert config["platform_scan_yaw_offsets"][0] == 0.0
    assert config["platform_scan_tcp_z_offsets"][0] == 0.0
    assert len(config["platform_scan_tcp_z_offsets"]) == len(
        config["platform_scan_yaw_offsets"]
    )
    assert config["platform_scan_tcp_tilt_offsets"] == [0.0, 0.30, 0.60]
    assert len(config["platform_scan_tcp_tilt_offsets"]) == len(
        config["platform_scan_yaw_offsets"]
    )
    assert min(config["platform_scan_tcp_z_offsets"]) < 0.0
    assert config["platform_scan_joint6_target"] == 1.57079632679
    assert config["platform_scan_joint6_target_tolerance"] == 0.15
    assert config["platform_direct_joint1_scan_offsets"] == [
        0.0, -0.45, 0.45
    ]
    assert config["platform_direct_joint1_max_velocity"] == 0.12
    assert config["platform_direct_joint1_max_acceleration"] == 0.12
    assert config["platform_direct_joint1_collision_sample_step"] == 0.04
    assert config["platform_direct_joint1_goal_tolerance"] == 0.03
    assert config["perceived_platform_size_x"] == 0.255
    assert config["perceived_platform_size_y"] == 0.230
    assert config["perceived_platform_size_z"] == 0.390
    assert config["platform_place_offset_x"] == -0.0075
    assert config["platform_place_offset_y"] == 0.045
    assert config["platform_place_side_approach_distance"] == 0.08
    assert config["platform_place_yaw_candidate_count"] == 48
    assert config["platform_place_offset_fallback_scales"] == [
        1.0, 0.5, 0.0
    ]
    assert config["platform_place_ik_timeout"] == 0.50
    assert config["platform_place_velocity_scaling_factor"] == 0.054
    assert config["platform_place_acceleration_scaling_factor"] == 0.00972
    assert config["place_release_clearance"] == 0.002
    assert config["platform_support_approach_height"] == 0.020
    assert config["platform_support_descent_steps"] == 4
    assert config["platform_physical_support_extra_descent"] == 0.023
    assert config["platform_physical_support_extra_descent_steps"] == 8
    assert config["platform_physical_support_settle_seconds"] == 1.0
    assert config["platform_remove_pickup_collision_for_support"] is True
    assert config["platform_release_fingertip_downward_angle"] == 0.07
    assert (
        config["platform_release_minimum_fingertip_downward_angle"]
        == 0.05
    )
    assert config["platform_post_release_settle_seconds"] == 1.0
    assert config["platform_extract_velocity_scaling_factor"] == 0.081
    assert config["platform_extract_acceleration_scaling_factor"] == 0.0243
    assert config["platform_release_extract_half_width"] == 0.011
    assert config["platform_place_max_vertical_tilt"] == 0.65
    assert config["platform_edge_margin"] == 0.005
    assert "scripts/aruco_platform_pose_node.py" in cmake
    assert "scanForPlatformPose" in source
    assert "resetOrRestartPlatformPerceptionAfterMotion" in source
    assert "restarting a stationary sample" in source
    assert "maximum_joint6_limit_adjustment = 0.06" in source
    assert "Clamping only" in source
    assert "non-wrist or large-limit solution" in source
    assert "target_pose.position.z += z_offset" in source
    assert "reference_orientation * local_camera_tilt" in source
    assert "Positive " in source
    assert "local-X tilt points the eye-in-hand camera" in source
    assert "toward the 390 mm platform" in source
    assert "executeDirectJoint1Target" in source
    assert '"/arm_controller/follow_joint_trajectory"' in source
    assert "GetStateValidity" in source
    assert "collisionCheckDirectJoint1Path" in source
    assert "joint2-joint6 remain at their measured values" in source
    assert "MoveIt planning is not used" in source
    assert "perceived_drop_platform" in source
    assert "Platform pose latched in base_link" in source
    assert "before the perceived platform collision" in source
    assert 'attached.object.header.frame_id = "tcp_link"' in source
    assert "base_to_tcp.inverseTimes(base_to_primitive)" in source
    assert 'arm.getCurrentPose("tcp_link").pose' in source
    assert "ambiguous_or_scan_unsafe" in source
    assert "No unambiguous platform top pose was found" in source
    assert "preserving the loaded gripper " in source
    assert "upright horizontal-side-place" in source
    assert "platform_horizontal_side_advance_failed_hold_preserved" in source
    assert "trajectoryMaintainsDownwardReleaseFingertips" in source
    assert "platform_release_minimum_fingertip_downward_angle" in source
    assert "Release fingertip check" in source
    assert "Platform support descent" in source
    assert "minimum_body_normal_projection" in source
    assert "Physical platform-support calibration descent" in source
    assert "physical_platform_support_descent_failed_hold_preserved" in source
    assert "switching only the loaded placement stages" in source
    assert "platform_extract_velocity_scaling_factor" in source
    assert "Post-place axial handle extraction" in source
    assert "Restoring the pickup-platform collision surface" in source


def test_real_pick_failure_preserves_hold_and_pick_stage_lowers_first():
    source = _read("src/pick_by_xyz.cpp")
    assert "Preserving the latched PiPER gripper hold until" in source
    assert "return_to_grasp_before_release" in source
    assert "retreat_after_pick_only" in source
    assert "force_manager.stopEffort(return_code == 0)" in source
    assert "pregrasp_joint2_offset" in source
    assert "pregrasp_joint5_offset" in source
    assert "pregrasp_joint_offsets" in source
    assert "if (move_to_named_pregrasp)" in source
    assert '"approach directly from the current arm state."' in source


def test_real_pick_uses_supported_two_stage_platform_release():
    source = _read("src/pick_by_xyz.cpp")
    config = yaml.safe_load(_read("config/takeaway_bag_pick_real.yaml"))[
        "pick_takeaway_bag"
    ]["ros__parameters"]

    assert config["gripper_pregrasp_open"] == 0.020
    assert config["gripper_release_open"] == 0.020
    assert config["platform_release_extract_half_width"] == 0.011
    assert config["grasp_insertion_depth"] == 0.0
    assert config["grasp_target_semantics"] == "aruco_relative_tcp"
    assert config["direct_grasp_without_cartesian_alignment"] is True
    assert config["approach_distance"] == 0.0
    assert config["retreat_after_pick_only"] is False
    assert config["finger_thickness"] == 0.0265
    assert config["minimum_gap_clearance"] == 0.005
    assert config["inner_finger_gap_bias"] == 0.005
    assert config["supervised_insertion"] is False
    assert config["supervised_close_confirmation"] is False
    assert "require_adaptive_insertion_depth" in source
    assert "observation waypoint %d" in source
    assert "insertionDepthCandidates" in source
    assert "Executing strict Cartesian alignment" in source
    assert "Planning directly to the final TCP close target" in source
    assert "without a Cartesian retraction stage" in source
    assert "only a complete path is executable" in source
    assert "rebaseDownstreamPoses" in source
    assert "Automatic continuous Cartesian insertion is disabled" in source
    assert "gripper_open" not in config
    assert '"gripper_pregrasp_open"' in source
    assert '"gripper_release_open"' in source
    assert "gripper_pregrasp_open <= 0.0" in source
    assert (
        "gripper_release_open - gripper_pregrasp_open" in source
    )
    assert (
        "if (!setGripperPosition(\n"
        "            gripper,\n"
        "            gripper_pregrasp_open," in source
    )
    release_section = source[source.index(
        '"12. Atomically handing gripper hold'
    ):]
    assert (
        "if (!setGripperPosition(\n"
            "            gripper,\n"
        "            initial_release_half_width," in release_section
    )
    assert "platform_release_extract_half_width" in release_section
    assert "Post-place axial handle extraction" in release_section
    assert (
        "if (!setGripperPosition(\n"
        "                gripper,\n"
        "                gripper_release_open," in release_section
    )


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
    assert config["lift_pitch_offset"] == 0.0


def test_bridge_atomically_hands_hold_to_validated_gripper_trajectory():
    source = (
        REPOSITORY_ROOT / "src/piper/piper/real_trajectory_bridge.py"
    ).read_text(encoding="utf-8")
    assert "group == 'gripper' and self._gripper_hold_enabled" in source
    assert "atomic_gripper_handoff = True" in source
    assert "intermediate overshoot is forbidden" in source
    assert "the gripper was NOT opened" in source
