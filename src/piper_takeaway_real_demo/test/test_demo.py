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


def valid_statuses():
    perception = {
        'valid': True,
        'marker_to_handle_configured': True,
        'target_semantics': 'handle_center',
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


def test_status_parser_rejects_non_objects():
    module = load_coordinator()
    assert module.parse_status('{"valid": true}') == {'valid': True}
    assert module.parse_status('[]') == {}
    assert module.parse_status('not-json') == {}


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
    assert "'perception_pose_semantics': 'handle_center'" in source
    assert "'hold_after_lift_seconds': hold_seconds" in source
    assert "'grasp_pitch': grasp_pitch" in source
    assert "'lift_pitch_offset': lift_pitch_offset" in source
    assert "'reference_bag_yaw': reference_bag_yaw" in source
    assert "'gripper_open': gripper_open" in source
    assert "'use_sim_joint_limits': LaunchConfiguration(" in source
    assert "'gripper_open',\n            default_value='0.020'" in source
    assert "'lift_pitch_offset',\n            default_value='-0.10'" in source
    assert "'camera_namespace': 'd435'" in source
    assert "default_value='/d435/camera/color/image_raw'" in source
    assert "default_value='/d435/camera/color/camera_info'" in source
    assert 'MOVE_REAL_PIPER_VISION_PICK_HOLD' in source


def test_new_config_uses_measured_physical_handle_transform():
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

    coordinator = config[
        'piper_takeaway_real_demo'
    ]['ros__parameters']
    assert coordinator['ready_sample_count'] >= 5
    assert coordinator['bridge_status_topic'] == (
        '/piper_real_trajectory_bridge/status'
    )
    task = config['pick_takeaway_bag']['ros__parameters']
    pick_input = config['takeaway_pick_input']['ros__parameters']
    assert pick_input['workspace_min'] == [-0.55, -0.55, -0.35]
    assert pick_input['workspace_max'] == [0.70, 0.55, 0.40]
    assert task['bag_length'] == 0.20
    assert task['grasp_insertion_depth'] == 0.025
    assert task['workspace_min_z'] == -0.35
    assert task['derive_pickup_platform_z_from_perception'] is True


def test_readme_documents_observation_and_execution_modes():
    guide = (ROOT / 'README_ZH.md').read_text(encoding='utf-8')
    assert 'start_motion_task:=false' in guide
    assert 'start_motion_task:=true' in guide
    assert '/piper_takeaway_real_demo/execute' in guide
    assert 'marker_to_handle_configured: true' in guide
    assert 'hold_seconds:=10.0' in guide
    assert '/d435/camera/color/image_raw' in guide
    assert 'pickup_surface_z' not in guide
