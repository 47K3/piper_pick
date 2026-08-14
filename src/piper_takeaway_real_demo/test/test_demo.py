import ast
import importlib.util
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def load_coordinator():
    path = ROOT / 'piper_takeaway_real_demo' / 'coordinator.py'
    spec = importlib.util.spec_from_file_location('demo_coordinator', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_real_bag_recorder():
    path = (
        ROOT
        / 'piper_takeaway_real_demo'
        / 'real_bag_recorder.py'
    )
    spec = importlib.util.spec_from_file_location('real_bag_recorder', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def valid_statuses():
    perception = {
        'valid': True,
        'marker_to_handle_configured': True,
        'target_semantics': 'handle_apex',
        'target_frame': 'base_link',
    }
    pick_input = {
        'state': 'perception_ready',
        'fresh': True,
        'expected_frame': 'base_link',
    }
    bridge = {
        'execution_enabled': True,
        'feedback_fresh': True,
        'arm_status_normal': True,
        'active_group': None,
        'gripper_hold_enabled': False,
    }
    return perception, pick_input, bridge


def test_readiness_requires_all_three_interfaces():
    module = load_coordinator()
    statuses = valid_statuses()
    assert module.readiness_reason(*statuses, 'base_link') == (
        True,
        'ready',
    )

    perception, pick_input, bridge = valid_statuses()
    perception['marker_to_handle_configured'] = False
    assert module.readiness_reason(
        perception,
        pick_input,
        bridge,
        'base_link',
    ) == (False, 'marker_to_handle_not_configured')

    perception, pick_input, bridge = valid_statuses()
    bridge['execution_enabled'] = False
    assert module.readiness_reason(
        perception,
        pick_input,
        bridge,
        'base_link',
    ) == (False, 'trajectory_bridge_locked')


def test_completed_observation_latch_replaces_live_visibility_only():
    module = load_coordinator()
    perception, pick_input, bridge = valid_statuses()
    perception['valid'] = False

    assert module.readiness_reason(
        perception,
        pick_input,
        bridge,
        'base_link',
    ) == (False, 'perception_not_stable')
    assert module.readiness_reason(
        perception,
        pick_input,
        bridge,
        'base_link',
        allow_latched_target=True,
    ) == (True, 'ready')

    observation = {
        'interface_version': 'piper_active_observation/v3',
        'state': 'FOUND',
        'stable_target_seen': True,
        'active': False,
    }
    assert module.observation_target_latched(observation) is True
    observation['interface_version'] = 'unexpected/version'
    assert module.observation_target_latched(observation) is False

    perception['target_semantics'] = 'unknown'
    assert module.readiness_reason(
        perception,
        pick_input,
        bridge,
        'base_link',
        allow_latched_target=True,
    ) == (False, 'unexpected_target_semantics')


def test_status_parser_rejects_non_objects():
    module = load_coordinator()
    assert module.parse_status('{"valid": true}') == {'valid': True}
    assert module.parse_status('[]') == {}
    assert module.parse_status('not-json') == {}


def test_startup_safe_park_gate_requires_verified_ready_status():
    module = load_coordinator()
    assert module.startup_safe_park_reason({}, False) == (
        True,
        'startup_safe_park_not_required',
    )
    assert module.startup_safe_park_reason({}, True) == (
        False,
        'waiting_for_startup_safe_park_status',
    )
    status = {
        'interface_version': 'piper_startup_safe_park/v1',
        'state': 'MOVING',
        'bridge_armed': True,
        'at_safe_park': False,
    }
    assert module.startup_safe_park_reason(status, True) == (
        False,
        'startup_safe_park_moving',
    )
    status.update(state='READY', at_safe_park=True)
    assert module.startup_safe_park_reason(status, True) == (
        True,
        'startup_safe_park_ready',
    )
    status['bridge_armed'] = False
    assert module.startup_safe_park_reason(status, True) == (
        False,
        'startup_safe_park_bridge_not_armed',
    )


def test_active_observation_starts_only_for_missing_marker_and_safe_bridge():
    module = load_coordinator()
    perception = {
        'valid': False,
        'state': 'waiting_for_marker',
        'input_age_seconds': None,
        'marker_to_handle_configured': True,
    }
    bridge = valid_statuses()[2]
    assert module.observation_start_reason(
        perception, bridge, False, 1.0
    ) == (True, 'marker_missing_and_bridge_safe')

    assert module.observation_start_reason(
        perception, bridge, True, 1.0
    ) == (False, 'pick_motion_in_progress')

    perception['state'] = 'collecting:4/15'
    perception['input_age_seconds'] = 0.1
    assert module.observation_start_reason(
        perception, bridge, False, 1.0
    ) == (True, 'marker_visible_requires_observation_latch')

    perception['valid'] = True
    assert module.observation_start_reason(
        perception, bridge, False, 1.0
    ) == (True, 'marker_visible_requires_observation_latch')

    perception['state'] = 'waiting_for_marker'
    perception['input_age_seconds'] = None
    bridge['gripper_hold_enabled'] = True
    assert module.observation_start_reason(
        perception, bridge, False, 1.0
    ) == (False, 'gripper_hold_active')


def test_launch_is_standalone_and_uses_existing_moveit_task():
    source = (
        ROOT / 'launch' / 'takeaway_vision_pick_hold.launch.py'
    ).read_text(encoding='utf-8')
    ast.parse(source)
    assert "package='realsense2_camera'" not in source
    assert "'rs_launch.py'" in source
    assert "package='aruco_ros'" in source
    assert "executable='aruco_handle_pose_node.py'" in source
    assert "executable='takeaway_pick_input_node.py'" in source
    assert "executable='pick_by_xyz'" in source
    assert "'use_perception_pose': True" in source
    assert "'perception_pose_semantics': 'handle_apex'" in source
    assert "'hold_after_lift_seconds': hold_seconds" in source
    assert "'grasp_pitch': grasp_pitch" in source
    assert "'lift_pitch_offset': lift_pitch_offset" in source
    assert "'reference_bag_yaw': reference_bag_yaw" in source
    assert "'use_adaptive_insertion_depth': False" in source
    assert "'alignment_only_grasp': False" in source
    assert "'direct_grasp_without_cartesian_alignment': True" in source
    assert "'retreat_after_pick_only': False" in source
    assert (
        "'gripper_pregrasp_open': gripper_pregrasp_open" in source
    )
    assert "'gripper_release_open': gripper_release_open" in source
    assert "'use_sim_joint_limits': LaunchConfiguration(" in source
    assert "'motion_config'," in source
    assert "'max_planned_joint_speed': LaunchConfiguration(" in source
    assert "'arm_speed_percent': LaunchConfiguration(" in source
    assert "executable='active_observation'" in source
    assert "executable='startup_safe_park'" in source
    assert "executable='piper_camera_collision_model'" in source
    assert "package='rqt_image_view'" in source
    assert "executable='rqt_image_view'" in source
    assert "'show_camera_view',\n            default_value='true'" in source
    assert "'startup_safe_park',\n            default_value='true'" in source
    assert "'startup_safe_park_required': ParameterValue(" in source
    assert 'TimerAction(period=6.0, actions=[startup_safe_park])' in source
    assert "'active_observation'," in source
    assert "parameters=[task_config, demo_config, {" in source
    assert (
        "'gripper_pregrasp_open',\n            default_value='0.020'"
        in source
    )
    assert (
        "'gripper_release_open',\n            default_value='0.020'"
        in source
    )
    assert "'lift_pitch_offset',\n            default_value='0.0'" in source
    assert "'camera_namespace': 'd435'" in source
    assert "default_value='/d435/camera/color/image_raw'" in source
    assert "default_value='/d435/camera/color/camera_info'" in source
    assert "'active_observation',\n            default_value='true'" in source
    assert "'arm_speed_percent', default_value='7.5'" in source
    assert "'gripper_speed_percent', default_value='4.5'" in source
    assert "'use_sim_joint_limits', default_value='true'" in source
    assert "'grasp_pitch', default_value='1.50'" in source
    assert "'target_timeout', default_value='1200.0'" in source
    assert 'MOVE_REAL_PIPER_VISION_PICK_HOLD' in source
    assert 'MOVE_REAL_PIPER_VISION_PICK_PLATFORM_PLACE' in source
    assert "executable='aruco_platform_pose_node.py'" in source
    assert "'platform_place',\n            default_value='false'" in source
    assert "'perception_guided_place_after_carry': platform_place" in source
    assert '_validate_platform_calibration' in source
    assert 'blocked before any pick motion' in source


def test_fast_motion_profile_is_bounded_and_keeps_safety_invariants():
    profile = yaml.safe_load(
        (ROOT / 'config' / 'takeaway_fast_motion.yaml').read_text(
            encoding='utf-8'
        )
    )['pick_takeaway_bag']['ros__parameters']

    assert profile['arm_velocity_scaling_factor'] == 0.06
    assert profile['arm_acceleration_scaling_factor'] == 0.01
    assert profile['lift_velocity_scaling_factor'] == 0.05
    assert profile['lift_acceleration_scaling_factor'] == 0.005
    assert profile['arm_velocity_scaling_factor'] * 5.0 < 0.35
    assert profile['lift_velocity_scaling_factor'] * 5.0 < 0.35
    assert profile['enforce_physical_joint_constraints'] is True
    assert profile['physical_joint_limit_inset'] == 0.0005
    assert profile['use_gazebo_grasp_lock'] is False
    assert profile['gripper_force_backend'] == 'piper_joint_command'


def test_fast_launch_selects_profile_without_bypassing_guards():
    source = (
        ROOT / 'launch' / 'takeaway_fast_pick.launch.py'
    ).read_text(encoding='utf-8')
    ast.parse(source)

    assert "'takeaway_fast_motion.yaml'" in source
    assert "'start_motion_task', default_value='false'" in source
    assert "'confirmation', default_value=''" in source
    assert "'max_planned_joint_speed', default_value='0.35'" in source
    assert "'max_command_step', default_value='0.007'" in source
    assert "'arm_speed_percent', default_value='10.0'" in source
    assert "'use_sim_joint_limits', default_value='true'" in source
    assert "'grasp_pitch', default_value='1.50'" in source
    assert "'lift_pitch_offset', default_value='0.0'" in source
    assert "'active_observation', default_value='true'" in source
    assert "'show_camera_view', default_value='true'" in source
    assert "'startup_safe_park', default_value='true'" in source
    assert (
        "'gripper_pregrasp_open', default_value='0.020'" in source
    )
    assert "'gripper_release_open', default_value='0.020'" in source
    assert 'set_execution_enabled' not in source


def test_startup_safe_park_is_low_speed_and_gates_search():
    picker_root = ROOT.parent / 'piper_pick_demo'
    source = (
        picker_root / 'src' / 'startup_safe_park.cpp'
    ).read_text(encoding='utf-8')
    cmake = (picker_root / 'CMakeLists.txt').read_text(encoding='utf-8')
    config = yaml.safe_load(
        (
            picker_root / 'config' / 'takeaway_bag_pick_real.yaml'
        ).read_text(encoding='utf-8')
    )['piper_startup_safe_park']['ros__parameters']
    coordinator = (
        ROOT / 'piper_takeaway_real_demo' / 'coordinator.py'
    ).read_text(encoding='utf-8')

    assert 'piper_msgs::srv::Enable' in source
    assert 'piper_startup_safe_park/v1' in source
    assert 'getAttachedObjects' in source
    assert 'setBridgeEnabled(false' in source
    assert 'startup_safe_park' in cmake
    assert config['safe_park_joints'] == [0.0, 0.10, -0.10, 0.0, 0.35, 0.0]
    assert config['velocity_scaling_factor'] <= 0.03
    assert config['acceleration_scaling_factor'] <= 0.005
    assert 'startup_safe_park_reason' in coordinator
    assert 'if not startup_ready:' in coordinator


def test_local_config_keeps_calibration_and_global_config_owns_motion():
    config = yaml.safe_load(
        (ROOT / 'config' / 'takeaway_real_demo.yaml').read_text(
            encoding='utf-8'
        )
    )
    perception = config['aruco_handle_pose']['ros__parameters']
    assert perception['marker_id'] == 582
    assert perception['marker_to_handle_configured'] is True
    assert perception['marker_to_handle_xyz'] == [0.0, 0.105, -0.0505]
    assert perception['marker_to_handle_quaternion'] == [
        0.7071067812,
        0.0,
        0.0,
        0.7071067812,
    ]
    assert perception['target_frame'] == 'base_link'
    assert perception['stable_sample_count'] >= 10

    platform = config['aruco_platform_pose']['ros__parameters']
    assert platform['marker_id'] == 582
    assert platform['marker_to_top_configured'] is True
    assert platform['marker_to_top_xyz'] == [0.062, 0.065, -0.1275]
    assert platform['marker_to_top_quaternion'] == [-0.5, 0.5, 0.5, 0.5]
    assert platform['minimum_marker_distance_to_tcp'] >= 0.25
    assert platform['image_check_period_seconds'] == 0.10
    assert (
        platform['image_check_period_seconds']
        < platform['marker_count_max_age_seconds']
    )
    assert platform['platform_pose_topic'] == (
        '/takeaway_platform/top_center_pose_base'
    )

    coordinator = config[
        'piper_takeaway_real_demo'
    ]['ros__parameters']
    assert coordinator['ready_sample_count'] >= 5
    assert coordinator['bridge_status_topic'] == (
        '/piper_real_trajectory_bridge/status'
    )
    assert 'pick_takeaway_bag' not in config
    assert 'takeaway_pick_input' not in config
    assert 'piper_active_observation' not in config

    global_config = yaml.safe_load(
        (
            ROOT.parent
            / 'piper_pick_demo/config/takeaway_bag_pick_real.yaml'
        ).read_text(encoding='utf-8')
    )
    task = global_config['pick_takeaway_bag']['ros__parameters']
    pick_input = global_config[
        'takeaway_pick_input'
    ]['ros__parameters']
    assert pick_input['workspace_min'] == [-0.55, -0.55, -0.35]
    assert pick_input['workspace_max'] == [0.90, 0.55, 0.65]
    assert task['bag_length'] == 0.20
    assert task['grasp_insertion_depth'] == 0.0
    assert task['use_adaptive_insertion_depth'] is False
    assert 'adaptive_minimum_insertion_depths' not in task
    assert task['minimum_grasp_insertion_depth'] == 0.0
    assert task['insertion_fallback_step'] == 0.002
    assert task['cartesian_insertion_required_fraction'] == 1.0
    assert task['grasp_target_semantics'] == 'aruco_relative_tcp'
    assert task['aruco_marker_to_handle_quaternion'] == [
        0.7071067812,
        0.0,
        0.0,
        0.7071067812,
    ]
    assert task['aruco_tcp_offset_from_handle_xyz'] == [
        0.0,
        0.010,
        0.0155,
    ]
    effective_marker_to_tcp = [
        round(handle + correction, 6)
        for handle, correction in zip(
            perception['marker_to_handle_xyz'],
            task['aruco_tcp_offset_from_handle_xyz'],
        )
    ]
    assert effective_marker_to_tcp == [0.0, 0.115, -0.035]
    assert task['approach_distance'] == 0.0
    assert task['finger_thickness'] == 0.0265
    assert task['minimum_gap_clearance'] == 0.005
    assert task['inner_finger_gap_bias'] == 0.005
    assert task['supervised_insertion'] is False
    assert task['supervised_close_confirmation'] is False
    assert task['autonomous_cartesian_insertion_enabled'] is False
    assert task['alignment_only_grasp'] is False
    assert task['direct_grasp_without_cartesian_alignment'] is True
    assert task['retreat_after_pick_only'] is False
    assert task['workspace_min_z'] == -0.35
    assert task['derive_pickup_platform_z_from_perception'] is True
    assert task['grasp_pitch'] == 1.50
    assert task['lift_pitch_offset'] == 0.0
    assert task['reference_bag_yaw'] == -1.57079632679
    assert task['hold_after_lift_seconds'] == 10.0
    assert task['perception_guided_place_after_carry'] is False
    assert task['perceived_platform_size_x'] == 0.255
    assert task['perceived_platform_size_y'] == 0.230
    assert task['perceived_platform_size_z'] == 0.390
    assert task['platform_place_offset_x'] == -0.0075
    assert task['platform_place_offset_y'] == 0.045
    assert task['preset_carry_after_grasp'] is True
    assert task['dynamic_carry_target_selection'] is True
    assert task['direct_carry_after_grasp'] is False
    assert task['max_carry_wrist_rotation'] == 0.75
    assert task['carry_pose_joints'] == [
        0.014897176,
        0.300909000,
        -0.670181036,
        0.000000000,
        0.200658332,
        1.569715784,
    ]
    assert task['dynamic_carry_min_joint_limit_margin'] == 0.10
    assert task['dynamic_carry_orientation_tilt_range'] == 0.60
    assert task['dynamic_carry_orientation_tilt_step'] == 0.15
    assert task['dynamic_carry_joint6_target'] == 1.57079632679
    assert task['dynamic_carry_joint6_target_tolerance'] == 0.15
    assert task['dynamic_carry_max_abs_tcp_y'] == 0.04
    assert task['dynamic_carry_max_joint6_velocity'] == 0.10
    assert task['dynamic_carry_max_joint6_acceleration'] == 0.65
    assert task['dynamic_carry_max_tcp_radius'] == 0.23
    assert task['dynamic_carry_settle_seconds'] == 1.0
    assert task['direct_carry_retract_distance'] == 0.16
    assert task['direct_carry_target_tcp_z'] == 0.50
    assert task['direct_carry_cartesian_required_fraction'] == 1.0
    assert task['direct_carry_max_orientation_deviation'] <= 0.05
    assert task['direct_carry_max_vertical_tilt'] <= 0.10
    assert 'preserve_grasp_wrist_during_direct_carry' not in task

    observer = global_config[
        'piper_active_observation'
    ]['ros__parameters']
    waypoints = observer['scan_waypoints']
    assert len(waypoints) % 6 == 0
    assert len(waypoints) // 6 == 9
    joint1 = waypoints[0::6]
    joint5 = waypoints[4::6]
    assert min(joint1) == -0.55
    assert max(joint1) == 0.55
    assert min(joint5) == -0.35
    assert max(joint5) == 0.35
    assert waypoints[-6:] == observer['safe_park_joints']
    assert 'waypoint_insertion_depths' not in observer
    assert observer['velocity_scaling_factor'] == 0.045
    assert observer['acceleration_scaling_factor'] == 0.0075
    assert observer['physical_joint_limit_inset'] == 0.0005


def test_active_observation_uses_moveit_and_guarded_joint_constraints():
    picker_root = ROOT.parent / 'piper_pick_demo'
    source = (picker_root / 'src' / 'active_observation.cpp').read_text(
        encoding='utf-8'
    )
    cmake = (picker_root / 'CMakeLists.txt').read_text(encoding='utf-8')

    assert 'MoveGroupInterface' in source
    assert 'setPathConstraints' in source
    assert 'physicalJointConstraints' in source
    assert 'safe_park_tolerance' in source
    assert 'raw_marker_topic' in source
    assert 'stable_target_topic' in source
    assert 'cameraCollisionReady' in source
    assert 'sensor_msgs::msg::CameraInfo' not in source
    assert 'center_roi_' not in source
    assert 'centered_confirmation_samples' not in source
    assert 'rawMarkerFresh()' in source
    assert 'target_publisher_->publish' in source
    assert 'piper_active_observation/v3' in source
    assert 'resetPerceptionFilter' in source
    assert 'perception_reset_service' in source
    assert 'ERROR_COLLISION_MODEL' in source
    assert 'ERROR_CAMERA_INFO' not in source
    assert 'ERROR_PERCEPTION_RESET' in source
    assert 'arm_.stop()' in source
    assert 'return_to_safe_park_on_found' in source
    assert 'stable_target_published_from_search_pose' in source
    assert 'current_search_pose_is_grasp_planning_start' in source
    assert 'returnToSafePark' in source
    assert 'publishBufferedTarget' in source
    assert 'insertion_depth_publisher_->publish' in source
    assert 'marker_interrupt_' not in source
    assert 'add_executable(\n  active_observation' in cmake


def test_readme_documents_observation_and_execution_modes():
    guide = (ROOT / 'README_ZH.md').read_text(encoding='utf-8')
    assert 'start_motion_task:=false' in guide
    assert 'start_motion_task:=true' in guide
    assert '/piper_takeaway_real_demo/execute' in guide
    assert 'marker_to_handle_configured: true' in guide
    assert 'hold_seconds:=10.0' in guide
    assert '/d435/camera/color/image_raw' in guide
    assert 'pickup_surface_z' not in guide
    assert 'gripper_pregrasp_open:=0.020' in guide
    assert 'gripper_release_open:=0.020' in guide
    assert 'gripper_open:=0.035' not in guide


def test_real_bag_recorder_excludes_camera_images_and_uses_zstd():
    module = load_real_bag_recorder()
    command = module.build_record_command(
        '/tmp/real_trial/rosbag',
        ['/go2/imu', '/go2/imu'],
    )

    assert command[:3] == ['ros2', 'bag', 'record']
    assert command[command.index('--compression-mode') + 1] == 'file'
    assert command[command.index('--compression-format') + 1] == 'zstd'
    assert command[command.index('--max-bag-size') + 1] == str(
        module.MAX_BAG_SIZE_BYTES
    )
    assert module.COMPRESSED_COLOR_TOPIC not in command
    assert module.RAW_COLOR_TOPIC not in command
    assert '/pick_takeaway_bag/carry_status' in command
    assert '/takeaway_platform/top_center_pose_base_raw' in command
    assert '/takeaway_platform/top_center_pose_base' in command
    assert '/takeaway_platform/status' in command
    assert command.count('/go2/imu') == 1

    try:
        module.build_record_command('/tmp/real_trial/rosbag', [
            module.COMPRESSED_COLOR_TOPIC,
        ])
    except ValueError as exc:
        assert 'D435 image recording is disabled' in str(exc)
    else:
        raise AssertionError('compressed RGB topic was unexpectedly accepted')

    try:
        module.build_record_command(
            '/tmp/real_trial/rosbag',
            [module.RAW_COLOR_TOPIC],
        )
    except ValueError as exc:
        assert 'D435 image recording is disabled' in str(exc)
    else:
        raise AssertionError('raw RGB topic was unexpectedly accepted')


def test_real_bag_recorder_is_installed_and_documented():
    setup_source = (ROOT / 'setup.py').read_text(encoding='utf-8')
    guide = (ROOT / 'README_ZH.md').read_text(encoding='utf-8')
    assert 'takeaway_record_real_experiment = ' in setup_source
    assert '不记录任何 D435 图像话题' in guide
    assert '--compression-mode file' in guide
    assert 'takeaway_record_real_experiment' in guide


def test_ready_executor_requires_a_fresh_lifecycle_before_execute():
    setup_source = (ROOT / 'setup.py').read_text(encoding='utf-8')
    source = (
        ROOT / 'piper_takeaway_real_demo' / 'ready_executor.py'
    ).read_text(encoding='utf-8')
    guide = (ROOT / 'README_ZH.md').read_text(encoding='utf-8')

    assert 'takeaway_execute_on_ready = ' in setup_source
    assert "state != 'READY'" in source
    assert 'self.observed_non_ready = True' in source
    assert 'not self.observed_non_ready' in source
    assert 'self.client.call_async(Trigger.Request())' in source
    assert 'self.request_future is not None' in source
    assert 'takeaway_execute_on_ready' in guide


def test_pick_task_success_keeps_the_real_coordinator_one_shot():
    picker_root = ROOT.parent / 'piper_pick_demo'
    source = (picker_root / 'src' / 'pick_by_xyz.cpp').read_text(
        encoding='utf-8'
    )
    coordinator = (
        ROOT / 'piper_takeaway_real_demo' / 'coordinator.py'
    ).read_text(encoding='utf-8')
    assert 'piper_pick_task_result/v1' in source
    assert 'task_result_publisher->publish' in source
    assert 'self.task_succeeded = True' in coordinator
    assert 'self.observation_attempted = True' in coordinator
    assert 'or self.task_succeeded' in coordinator


def test_supervised_task_can_end_insertion_before_close_gate():
    picker_root = ROOT.parent / 'piper_pick_demo'
    source = (picker_root / 'src' / 'pick_by_xyz.cpp').read_text(
        encoding='utf-8'
    )
    assert '"~/finish_insertion"' in source
    assert 'SupervisedDecision::FinishInsertion' in source
    assert 'FINISH_INSERTION' in source
    assert 'Early-stop downstream poses rebased to actual TCP' in source
    assert 'grasp_pose = arm.getCurrentPose("tcp_link").pose' in source
    assert (
        'close_gripper_after_handle_is_visually_between_fingers'
        in source
    )
    assert 'A separate gripper "\n                        "close confirmation' in source


def test_real_task_uses_direct_aruco_tcp_and_keeps_fallback_available():
    picker_root = ROOT.parent / 'piper_pick_demo'
    source = (picker_root / 'src' / 'pick_by_xyz.cpp').read_text(
        encoding='utf-8'
    )
    launch_source = (
        ROOT / 'launch' / 'takeaway_vision_pick_hold.launch.py'
    ).read_text(encoding='utf-8')
    assert '"supervised_close_confirmation"' in source
    assert 'supervised_insertion || supervised_close_confirmation' in source
    assert 'Executing strict Cartesian alignment' in source
    assert 'Planning directly to the final TCP close target' in source
    assert 'without a Cartesian retraction stage' in source
    assert 'aruco_relative_tcp' in source
    assert 'insertionDepthCandidates' in source
    assert 'only a complete path is executable' in source
    assert 'No insertion target or ' in source
    assert 'insertion path was generated' in source
    assert (
        'cartesian_insertion_required_fraction' in source
    )
    assert 'Cartesian retraction are disabled' in launch_source
    assert 'insertion modes and adaptive insertion depths' in launch_source
    assert (
        'uses one configured Cartesian probe'
        not in launch_source
    )
