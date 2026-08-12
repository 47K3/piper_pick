"""Tests for the perception, pick-input, and Go2W integration boundary."""

import importlib.util
import math
from pathlib import Path
from xml.etree import ElementTree

from geometry_msgs.msg import PoseStamped
import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]


def load_script(name):
    path = ROOT / 'scripts' / name
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_marker_to_bag_transform_composition():
    module = load_script('aruco_bag_pose_node.py')
    position, quaternion = module.compose_pose(
        ((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
        (0.1, -0.2, 0.3),
        (0.0, 0.0, 0.0, 1.0),
    )
    assert position == (1.1, 1.8, 3.3)
    assert quaternion == (0.0, 0.0, 0.0, 1.0)


def test_marker_to_handle_transform_rotates_offset_in_marker_frame():
    module = load_script('aruco_handle_pose_node.py')
    half_sqrt = math.sqrt(0.5)
    position, quaternion = module.compose_pose(
        ((1.0, 2.0, 3.0), (0.0, 0.0, half_sqrt, half_sqrt)),
        (0.10, 0.0, 0.20),
        (0.0, 0.0, 0.0, 1.0),
    )
    assert math.isclose(position[0], 1.0, abs_tol=1.0e-9)
    assert math.isclose(position[1], 2.1, abs_tol=1.0e-9)
    assert math.isclose(position[2], 3.2, abs_tol=1.0e-9)
    assert all(math.isclose(left, right) for left, right in zip(
        quaternion,
        (0.0, 0.0, half_sqrt, half_sqrt),
    ))


def test_pose_average_handles_quaternion_sign_and_reports_spread():
    module = load_script('aruco_bag_pose_node.py')
    samples = [
        ((0.4, 0.0, 0.1), (0.0, 0.0, 0.0, 1.0)),
        ((0.402, 0.0, 0.1), (0.0, 0.0, 0.0, -1.0)),
    ]
    position, quaternion, position_std, yaw_std = module.average_pose(samples)
    assert position == (0.401, 0.0, 0.1)
    assert quaternion == (0.0, 0.0, 0.0, 1.0)
    assert math.isclose(position_std, 0.001)
    assert yaw_std == 0.0


def test_platform_marker_gate_rejects_duplicate_and_carried_bag_marker():
    module = load_script('aruco_platform_pose_node.py')
    ids = np.array([[582], [7], [582]], dtype=np.int32)
    assert module.matching_marker_count(ids, 582) == 2
    assert module.matching_marker_count(None, 582) == 0

    assert module.marker_candidate_reason(0, True, 0.50, 0.25) == (
        False,
        'platform_marker_not_visible',
    )
    assert module.marker_candidate_reason(2, True, 0.50, 0.25) == (
        False,
        'ambiguous_multiple_marker_582',
    )
    assert module.marker_candidate_reason(1, False, 0.50, 0.25) == (
        False,
        'marker_count_stale',
    )
    assert module.marker_candidate_reason(1, True, 0.20, 0.25) == (
        False,
        'marker_too_close_to_carried_bag',
    )
    assert module.marker_candidate_reason(1, True, 0.50, 0.25) == (
        True,
        'candidate_accepted',
    )


def test_platform_duplicate_check_throttle_uses_latest_period():
    module = load_script('aruco_platform_pose_node.py')
    assert module.periodic_check_due(None, 10.0, 0.10)
    assert not module.periodic_check_due(10.0, 10.099, 0.10)
    assert module.periodic_check_due(10.0, 10.10, 0.10)


def test_platform_top_horizontal_gate_uses_local_z_axis():
    module = load_script('aruco_platform_pose_node.py')
    assert math.isclose(
        module.local_z_alignment((0.0, 0.0, 0.0, 1.0)),
        1.0,
    )
    half_sqrt = math.sqrt(0.5)
    assert math.isclose(
        module.local_z_alignment((half_sqrt, 0.0, 0.0, half_sqrt)),
        0.0,
        abs_tol=1.0e-9,
    )


def test_upright_platform_leveling_removes_marker_pose_tilt():
    module = load_script('aruco_platform_pose_node.py')
    marker_to_top = (-0.5, 0.5, 0.5, 0.5)
    top_to_marker = (0.5, -0.5, -0.5, 0.5)
    tilt = 0.23
    tilted_top = (0.0, math.sin(tilt / 2.0), 0.0,
                  math.cos(tilt / 2.0))
    tilted_marker = module.quaternion_multiply(
        tilted_top,
        top_to_marker,
    )
    position, quaternion = module.level_upright_platform_pose(
        ((0.0, 0.0, 0.0), tilted_marker),
        (0.062, 0.065, -0.1275),
        marker_to_top,
    )
    assert all(math.isclose(left, right, abs_tol=1.0e-9)
               for left, right in zip(
                   position,
                   (0.1275, -0.062, 0.065),
               ))
    assert module.local_z_alignment(quaternion) == 1.0


def test_platform_top_solution_is_invariant_to_ninety_degree_camera_roll():
    module = load_script('aruco_platform_pose_node.py')
    marker_to_top = (-0.5, 0.5, 0.5, 0.5)
    marker_base = ((0.55, 0.08, 0.09), (0.5, -0.5, -0.5, 0.5))
    quarter_turn = math.sqrt(0.5)
    base_from_camera = (quarter_turn, 0.0, 0.0, quarter_turn)
    camera_from_base = (-quarter_turn, 0.0, 0.0, quarter_turn)
    marker_camera_quaternion = module.quaternion_multiply(
        camera_from_base,
        marker_base[1],
    )
    recovered_marker_quaternion = module.quaternion_multiply(
        base_from_camera,
        marker_camera_quaternion,
    )

    expected = module.level_upright_platform_pose(
        marker_base,
        (0.062, 0.065, -0.1275),
        marker_to_top,
    )
    recovered = module.level_upright_platform_pose(
        (marker_base[0], recovered_marker_quaternion),
        (0.062, 0.065, -0.1275),
        marker_to_top,
    )
    assert all(math.isclose(left, right, abs_tol=1.0e-9)
               for left, right in zip(expected[0], recovered[0]))
    assert all(math.isclose(left, right, abs_tol=1.0e-9)
               for left, right in zip(expected[1], recovered[1]))


def test_pick_input_rejects_wrong_frame_and_workspace():
    module = load_script('takeaway_pick_input_node.py')
    message = PoseStamped()
    message.header.frame_id = 'camera_color_optical_frame'
    message.pose.position.x = 0.47
    message.pose.orientation.w = 1.0
    valid, reason = module.validate_target(
        message,
        'base_link',
        ((0.30, -0.25, -0.20), (0.65, 0.25, 0.30)),
        0.1,
    )
    assert not valid
    assert 'Expected frame' in reason

    message.header.frame_id = 'base_link'
    message.pose.position.x = 0.80
    valid, reason = module.validate_target(
        message,
        'base_link',
        ((0.30, -0.25, -0.20), (0.65, 0.25, 0.30)),
        0.1,
    )
    assert not valid
    assert 'outside' in reason


def test_go2w_gateway_requires_fresh_settled_zero_command():
    module = load_script('go2w_takeaway_gateway.py')
    ready, _ = module.base_gate_state(10.0, None, None, 0.5, 1.0)
    assert not ready
    ready, _ = module.base_gate_state(10.0, 9.8, None, 0.5, 1.0)
    assert not ready
    ready, _ = module.base_gate_state(10.0, 9.8, 8.8, 0.5, 1.0)
    assert ready
    ready, reason = module.base_gate_state(10.0, 9.0, 8.0, 0.5, 1.0)
    assert not ready
    assert 'stale' in reason


def test_pipeline_assets_keep_motion_supervised_and_standard():
    config = yaml.safe_load(
        (ROOT / 'config' / 'takeaway_perception.yaml').read_text()
    )
    exporter = config['aruco_handle_pose']['ros__parameters']
    assert exporter['marker_to_handle_configured'] is False
    assert exporter['target_frame'] == 'base_link'
    assert exporter['marker_id'] == 582
    assert exporter['handle_pose_camera_topic'] == (
        '/takeaway_perception/handle_pose_camera'
    )
    assert exporter['handle_pose_base_topic'] == (
        '/takeaway_perception/handle_pose_base'
    )

    pick_input = config['takeaway_pick_input']['ros__parameters']
    assert pick_input['input_pose_topic'] == (
        '/takeaway_perception/handle_pose_base'
    )

    gateway = config['go2w_takeaway']['ros__parameters']
    assert gateway['cmd_vel_topic'] == '/cmd_vel'
    assert gateway['base_settle_seconds'] >= 1.0

    pick_source = (ROOT / 'src' / 'pick_by_xyz.cpp').read_text()
    assert 'use_perception_pose' in pick_source
    assert '/takeaway_pick/target_pose' in pick_source
    assert 'transient_local' in pick_source
    assert 'waitForPerceptionBagTarget' in pick_source
    assert 'perception_pose_semantics' in pick_source
    assert 'handle_apex' in pick_source
    assert 'inner_finger_gap_center' in pick_source

    real_launch = (
        ROOT / 'launch' / 'takeaway_bag_pick_real.launch.py'
    ).read_text()
    assert 'confirmation' in real_launch
    assert 'use_perception_pose' in real_launch
    assert 'perception_pose_semantics' in real_launch

    integration_launch = (
        ROOT / 'launch' / 'go2w_takeaway_integration.launch.py'
    ).read_text()
    assert "executable='aruco_handle_pose_node.py'" in integration_launch

    exporter_source = (
        ROOT / 'scripts' / 'aruco_handle_pose_node.py'
    ).read_text()
    assert 'self.handle_pose_base_topic, latched' in exporter_source

    system_launch = (
        ROOT / 'launch' / 'piper_real_system.launch.py'
    ).read_text()
    assert 'use_external_robot_description' in system_launch
    assert 'UnlessCondition(external_description)' in system_launch


def test_existing_go2_bag_model_and_pick_launch_share_handle_transform():
    simulation = yaml.safe_load(
        (ROOT / 'config' / 'takeaway_perception_go2_sim.yaml').read_text()
    )
    exporter = simulation['aruco_handle_pose']['ros__parameters']
    assert exporter['marker_to_handle_configured'] is True
    assert exporter['target_frame'] == 'base_link'
    assert exporter['marker_to_handle_xyz'] == [
        0.0, -0.084164, -0.0505
    ]
    half_sqrt = math.sqrt(0.5)
    assert all(math.isclose(actual, expected, abs_tol=1.0e-9)
               for actual, expected in zip(
                   exporter['marker_to_handle_quaternion'],
                   [half_sqrt, 0.0, 0.0, half_sqrt],
               ))

    model = ElementTree.parse(
        ROOT / 'models' / 'takeaway_bag_20x10x10.sdf'
    ).getroot()
    marker = model.find(
        ".//visual[@name='body_marker_582_visual']"
    )
    assert marker is not None
    assert marker.findtext('./geometry/plane/size') == '0.070 0.070'
    assert marker.findtext('./material/script/name') == 'Aruco/Marker582'

    go2_launch = (
        ROOT / 'launch' / 'go2_takeaway_bag_pick.launch.py'
    ).read_text()
    base_launch = (
        ROOT / 'launch' / 'takeaway_bag_pick.launch.py'
    ).read_text()
    assert 'go2w_takeaway_integration.launch.py' in go2_launch
    assert 'takeaway_perception_go2_sim.yaml' in go2_launch
    assert 'use_perception_pose' in go2_launch
    assert 'perception_pose_semantics' in base_launch
    assert '/takeaway_perception/handle_pose_base' in base_launch
