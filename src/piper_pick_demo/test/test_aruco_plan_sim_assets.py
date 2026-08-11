"""Asset and pure-helper tests for the optical ArUco planning simulation."""

import ast
import importlib.util
import math
from pathlib import Path
from xml.etree import ElementTree

from geometry_msgs.msg import Pose
import yaml


ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = ROOT.parents[1]


def load_script(name):
    path = ROOT / 'scripts' / name
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_marker_is_spawned_on_camera_optical_axis_facing_camera():
    module = load_script('sim_aruco_marker_spawner.py')
    position, orientation = module.marker_pose_from_camera(
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
        0.36,
    )
    assert position == (0.0, 0.0, 0.36)
    assert orientation == (1.0, 0.0, 0.0, 0.0)

    offset_position, offset_orientation = (
        module.marker_pose_from_camera_offset(
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 1.0),
            (0.14, -0.02, 0.36),
        )
    )
    assert offset_position == (0.14, -0.02, 0.36)
    assert offset_orientation == orientation

    model = ElementTree.fromstring(
        module.marker_model_xml(
            0.07,
            'file:///tmp/scripts',
            'file:///tmp/textures',
        )
    )
    assert model.findtext('./model/static') == 'true'
    assert model.findtext(
        './model/link/visual/geometry/plane/size'
    ) == '0.070000000 0.070000000'
    assert model.findtext(
        './model/link/visual/material/script/name'
    ) == 'Aruco/Marker582'


def test_d435_model_has_calibration_geometry_and_ros2_depth_plugin():
    path = (
        REPOSITORY_ROOT
        / 'src/piper_description/urdf/piper_description_gazebo.xacro'
    )
    root = ElementTree.parse(path).getroot()
    namespace = '{http://ros.org/wiki/xacro}'
    arguments = {
        item.get('name'): item.get('default')
        for item in root.findall(f'{namespace}arg')
    }
    assert arguments['camera_xyz'].startswith('-0.095132495458')
    assert arguments['camera_rpy'].startswith('-0.097436792138')

    camera = root.find("./link[@name='camera_link']")
    assert camera.find('visual/geometry/box').get('size') == (
        '0.025 0.090 0.025'
    )
    assert camera.find('collision/geometry/box').get('size') == (
        '0.030 0.095 0.030'
    )
    assert camera.find('inertial/mass').get('value') == '0.072'

    gazebo = root.find("./gazebo[@reference='camera_link']")
    sensor = gazebo.find("sensor[@name='d435_registered_depth']")
    assert sensor.get('type') == 'depth'
    plugin = sensor.find('plugin')
    assert plugin.get('filename') == 'libgazebo_ros_camera.so'
    assert plugin.findtext('camera_name') == 'color'
    assert plugin.findtext('frame_name') == 'camera_color_optical_frame'
    remappings = [item.text for item in plugin.findall('./ros/remapping')]
    assert any(
        'aligned_depth_to_color/image_raw' in item
        for item in remappings
    )


def test_body_marker_bag_model_has_known_handle_transform():
    module = load_script('sim_takeaway_bag_marker_spawner.py')
    model = ElementTree.fromstring(
        module.bag_marker_model_xml(
            0.07,
            'file:///tmp/scripts',
            'file:///tmp/textures',
            (0.0, 0.09, -0.03),
        )
    )
    assert model.findtext('./model/static') == 'true'
    marker = model.find(
        "./model/link/visual[@name='body_marker_visual']"
    )
    assert marker.findtext('./geometry/plane/size') == (
        '0.070000000 0.070000000'
    )
    handle = model.find(
        "./model/link/visual[@name='handle_grasp_patch']"
    )
    assert handle.findtext('pose').startswith(
        '0.000000000 0.090000000'
    )

    position, quaternion = module.compose_transform(
        (1.0, 2.0, 3.0),
        (0.0, 0.0, 0.0, 1.0),
        (0.0, 0.09, -0.03),
        (0.0, 0.0, 0.0, 1.0),
    )
    assert position == (1.0, 2.09, 2.97)
    assert quaternion == (0.0, 0.0, 0.0, 1.0)


def test_handle_plan_experiment_connects_body_marker_to_moveit():
    launch_path = ROOT / 'launch/piper_aruco_handle_plan_sim.launch.py'
    launch_source = launch_path.read_text(encoding='utf-8')
    ast.parse(launch_source)
    assert "executable='aruco_handle_pose_node.py'" in launch_source
    assert "executable='sim_takeaway_bag_marker_spawner.py'" in (
        launch_source
    )
    assert "executable='aruco_plan_validator'" in launch_source
    assert "LaunchConfiguration('execute_trajectory')" in launch_source

    config = yaml.safe_load(
        (ROOT / 'config/aruco_handle_plan_sim.yaml').read_text(
            encoding='utf-8'
        )
    )
    perception = config['aruco_handle_pose']['ros__parameters']
    spawner = config[
        'sim_takeaway_bag_marker_spawner'
    ]['ros__parameters']
    assert perception['marker_to_handle_configured'] is True
    assert perception['marker_to_handle_xyz'] == (
        spawner['marker_to_handle_xyz']
    )
    validator = config['aruco_plan_validator']['ros__parameters']
    assert validator['marker_pose_topic'] == (
        '/takeaway_perception/handle_pose_base'
    )
    monitor = config[
        'sim_aruco_validation_monitor'
    ]['ros__parameters']
    assert monitor['ground_truth_topic'] == (
        '/aruco_handle_plan_sim/handle_ground_truth'
    )


def test_active_observation_sim_validates_detection_latch_and_plan_only():
    launch_path = ROOT / 'launch/piper_active_observation_sim.launch.py'
    launch_source = launch_path.read_text(encoding='utf-8')
    ast.parse(launch_source)
    assert "executable='active_observation'" in launch_source
    assert "executable='sim_active_observation_fixture.py'" in launch_source
    assert "executable='aruco_plan_validator'" in launch_source

    configuration = yaml.safe_load(
        (ROOT / 'config/active_observation_sim.yaml').read_text(
            encoding='utf-8'
        )
    )
    observer = configuration[
        'piper_active_observation'
    ]['ros__parameters']
    assert 'camera_info_topic' not in observer
    assert not any(key.startswith('center_roi_') for key in observer)
    assert 'centered_confirmation_samples' not in observer
    assert observer['target_topic'] == '/piper_active_observation/target'
    assert observer['perception_reset_service'] == (
        '/aruco_handle_pose/reset_filter'
    )
    assert observer['perception_reset_timeout_seconds'] == 8.0
    assert observer['waypoint_dwell_seconds'] == 4.0
    assert 'marker_settle_seconds' not in observer
    fixture = configuration[
        'sim_active_observation_fixture'
    ]['ros__parameters']
    assert fixture['controller_goal_attempts'] == 3
    assert fixture['randomize_marker_pose'] is False
    assert fixture['random_marker_offset_x_range'] == [-0.18, 0.18]
    assert fixture['random_marker_offset_y_range'] == [-0.05, 0.05]
    assert fixture['random_marker_distance_range'] == [0.32, 0.42]
    monitor = configuration[
        'sim_aruco_validation_monitor'
    ]['ros__parameters']
    assert monitor['require_active_observation'] is True
    validator = configuration['aruco_plan_validator']['ros__parameters']
    assert validator['execute_trajectory'] is False
    assert validator['marker_pose_topic'] == (
        '/piper_active_observation/target'
    )


def test_random_active_observation_fixture_is_seeded_and_bounded():
    fixture_module = load_script('sim_active_observation_fixture.py')
    bounds = ((-0.18, 0.18), (-0.05, 0.05), (0.32, 0.42))
    first = fixture_module.randomized_camera_offset(
        20260806, 3, *bounds
    )
    repeated = fixture_module.randomized_camera_offset(
        20260806, 3, *bounds
    )
    next_trial = fixture_module.randomized_camera_offset(
        20260806, 4, *bounds
    )
    assert first == repeated
    assert first != next_trial
    assert bounds[0][0] <= first[0] <= bounds[0][1]
    assert bounds[1][0] <= first[1] <= bounds[1][1]
    assert bounds[2][0] <= first[2] <= bounds[2][1]

    launch_path = (
        ROOT / 'launch/piper_active_observation_random_sim.launch.py'
    )
    launch_source = launch_path.read_text(encoding='utf-8')
    ast.parse(launch_source)
    assert "'randomize_marker_pose': 'true'" in launch_source
    assert "LaunchConfiguration('random_seed')" in launch_source
    assert "'random_trial_index'" in launch_source


def test_wide_random_observation_profile_expands_target_and_scan_ranges():
    configuration = yaml.safe_load(
        (ROOT / 'config/active_observation_wide_sim.yaml').read_text(
            encoding='utf-8'
        )
    )
    observer = configuration[
        'piper_active_observation'
    ]['ros__parameters']
    waypoints = observer['scan_waypoints']
    assert len(waypoints) == 13 * 6
    assert min(waypoints[0::6]) == -0.90
    assert max(waypoints[0::6]) == 0.90
    assert min(waypoints[4::6]) == -0.55
    assert max(waypoints[4::6]) == 0.55
    assert waypoints[-6:] == observer['safe_park_joints']
    assert observer['velocity_scaling_factor'] <= 0.06

    fixture = configuration[
        'sim_active_observation_fixture'
    ]['ros__parameters']
    assert fixture['random_marker_offset_x_range'] == [-0.30, 0.30]
    assert fixture['random_marker_offset_y_range'] == [-0.10, 0.10]
    assert fixture['random_marker_distance_range'] == [0.28, 0.50]
    assert math.atan2(0.30, 0.28) < 0.90
    assert math.atan2(0.10, 0.28) < 0.55

    launch_path = (
        ROOT
        / 'launch/piper_active_observation_wide_random_sim.launch.py'
    )
    launch_source = launch_path.read_text(encoding='utf-8')
    ast.parse(launch_source)
    assert 'active_observation_wide_sim.yaml' in launch_source
    assert "'randomize_marker_pose': 'true'" in launch_source


def test_plan_experiment_defaults_to_plan_only_and_can_execute_on_request():
    launch_path = ROOT / 'launch/piper_aruco_plan_sim.launch.py'
    ast.parse(launch_path.read_text(encoding='utf-8'))
    launch_source = launch_path.read_text(encoding='utf-8')
    assert "LaunchConfiguration('execute_trajectory')" in launch_source
    assert "'execute_trajectory', default_value='false'" in launch_source
    assert "executable='aruco_plan_validator'" in launch_source

    planner_source = (
        ROOT / 'src/aruco_plan_validator.cpp'
    ).read_text(encoding='utf-8')
    assert 'arm.plan(plan)' in planner_source
    assert 'arm.execute(plan)' in planner_source
    assert '"execute_trajectory", false' in planner_source
    assert 'motion_executed ? "true" : "false"' in planner_source

    configuration = yaml.safe_load(
        (ROOT / 'config/aruco_plan_sim.yaml').read_text(
            encoding='utf-8'
        )
    )
    assert configuration[
        'aruco_plan_validator'
    ]['ros__parameters']['execute_trajectory'] is False
    assert configuration[
        'sim_aruco_validation_monitor'
    ]['ros__parameters']['expect_motion_execution'] is False

    gazebo_launch = (
        REPOSITORY_ROOT
        / 'src/piper_sim/piper_gazebo/launch/piper_with_gripper'
        / 'piper_gazebo.launch.py'
    ).read_text(encoding='utf-8')
    assert 'use_gui' in gazebo_launch
    assert "'gzserver'" in gazebo_launch


def test_simulation_identity_target_does_not_weaken_production_gate():
    simulation = yaml.safe_load(
        (ROOT / 'config/aruco_plan_sim.yaml').read_text(encoding='utf-8')
    )
    simulation_exporter = simulation[
        'aruco_bag_pose'
    ]['ros__parameters']
    assert simulation_exporter['marker_to_bag_configured'] is True
    assert simulation_exporter['marker_to_bag_xyz'] == [0.0, 0.0, 0.0]

    production = yaml.safe_load(
        (ROOT / 'config/takeaway_perception.yaml').read_text(
            encoding='utf-8'
        )
    )
    production_exporter = production[
        'aruco_handle_pose'
    ]['ros__parameters']
    assert production_exporter['marker_to_handle_configured'] is False


def test_validation_monitor_reports_position_and_orientation_errors():
    module = load_script('sim_aruco_validation_monitor.py')
    truth = Pose()
    truth.orientation.w = 1.0
    detected = Pose()
    detected.position.x = 0.01
    detected.position.y = -0.02
    detected.orientation.w = 1.0
    assert math.isclose(
        module.position_error(truth, detected),
        math.sqrt(0.0005),
    )
    assert module.quaternion_angle(truth, detected) == 0.0
