"""Run D435 ArUco recognition and one real PiPER pick/lift/hold cycle."""

import math
import os

from ament_index_python.packages import get_package_share_directory
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue


EXECUTION_CONFIRMATION = 'MOVE_REAL_PIPER_VISION_PICK_HOLD'
PLATFORM_EXECUTION_CONFIRMATION = (
    'MOVE_REAL_PIPER_VISION_PICK_PLATFORM_PLACE'
)


def _boolean(context, name):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in {'true', '1', 'yes', 'on'}:
        return True
    if value in {'false', '0', 'no', 'off'}:
        return False
    raise RuntimeError(f'{name} must be true or false')


def _finite_float(context, name):
    value = float(LaunchConfiguration(name).perform(context))
    if not math.isfinite(value):
        raise RuntimeError(f'{name} must be finite')
    return value


def _validate_platform_calibration(config_path):
    if not os.path.isfile(config_path):
        raise RuntimeError(f'demo_config is not a file: {config_path}')
    with open(config_path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream) or {}
    parameters = config.get('aruco_platform_pose', {}).get(
        'ros__parameters', {}
    )
    if parameters.get('marker_to_top_configured') is not True:
        raise RuntimeError(
            'Physical platform placement is blocked before any pick motion: '
            'aruco_platform_pose.marker_to_top_configured must be true after '
            'the side-marker-to-top-centre transform is measured.'
        )
    translation = parameters.get('marker_to_top_xyz')
    quaternion = parameters.get('marker_to_top_quaternion')
    if (
        not isinstance(translation, list)
        or len(translation) != 3
        or not all(math.isfinite(float(value)) for value in translation)
        or math.sqrt(sum(float(value) ** 2 for value in translation)) < 0.05
        or not isinstance(quaternion, list)
        or len(quaternion) != 4
        or not all(math.isfinite(float(value)) for value in quaternion)
        or math.sqrt(sum(float(value) ** 2 for value in quaternion)) < 0.5
    ):
        raise RuntimeError(
            'Physical platform placement is blocked: marker_to_top_xyz and '
            'marker_to_top_quaternion are incomplete or invalid.'
        )


def _motion_task(context, task_config, demo_config):
    if not _boolean(context, 'start_motion_task'):
        return [LogInfo(msg=(
            'Observation mode: MoveIt pick task is not started. Recognition '
            'and coordinates remain available.'
        ))]

    platform_place = _boolean(context, 'platform_place')
    required_confirmation = (
        PLATFORM_EXECUTION_CONFIRMATION
        if platform_place
        else EXECUTION_CONFIRMATION
    )
    confirmation = LaunchConfiguration('confirmation').perform(context)
    if confirmation != required_confirmation:
        raise RuntimeError(
            'Physical vision pick is blocked. Pass confirmation:='
            f'{required_confirmation} only for the execution run.'
        )
    if platform_place:
        _validate_platform_calibration(
            LaunchConfiguration('demo_config').perform(context)
        )

    lift_height = _finite_float(context, 'lift_height')
    hold_seconds = _finite_float(context, 'hold_seconds')
    gripper_force = _finite_float(context, 'gripper_force')
    gripper_pregrasp_open = _finite_float(
        context, 'gripper_pregrasp_open'
    )
    gripper_release_open = _finite_float(
        context, 'gripper_release_open'
    )
    grasp_pitch = _finite_float(context, 'grasp_pitch')
    lift_pitch_offset = _finite_float(context, 'lift_pitch_offset')
    reference_bag_yaw = _finite_float(context, 'reference_bag_yaw')
    target_timeout = _finite_float(context, 'target_timeout')
    start_delay = _finite_float(context, 'motion_start_delay')
    if not 0.01 <= lift_height <= 0.20:
        raise RuntimeError('lift_height must be in [0.01, 0.20] m')
    if not 1.0 <= hold_seconds <= 120.0:
        raise RuntimeError('hold_seconds must be in [1, 120] seconds')
    if not 0.5 <= gripper_force <= 3.0:
        raise RuntimeError('gripper_force must be in [0.5, 3.0]')
    if not 0.005 <= gripper_pregrasp_open <= 0.035:
        raise RuntimeError(
            'gripper_pregrasp_open must be in [0.005, 0.035] m'
        )
    if (
        not 0.005 <= gripper_release_open <= 0.035
        or not math.isclose(
            gripper_release_open,
            gripper_pregrasp_open,
            rel_tol=0.0,
            abs_tol=1.0e-9,
        )
    ):
        raise RuntimeError(
            'gripper_release_open must equal gripper_pregrasp_open and '
            'remain in [0.005, 0.035] m'
        )
    if not 0.0 < grasp_pitch < 3.14159265359:
        raise RuntimeError('grasp_pitch must be in (0, pi) rad')
    if not -0.40 <= lift_pitch_offset <= 0.40:
        raise RuntimeError('lift_pitch_offset must be in [-0.40, 0.40] rad')
    if not 0.0 < grasp_pitch + lift_pitch_offset < 3.14159265359:
        raise RuntimeError('lift pitch must remain in (0, pi) rad')
    if target_timeout <= 0.0:
        raise RuntimeError('target_timeout must be positive')
    if start_delay < 0.0:
        raise RuntimeError('motion_start_delay must be non-negative')

    target_frame = LaunchConfiguration('target_frame').perform(context)
    target_topic = LaunchConfiguration('target_pose_topic').perform(context)
    task_parameters = [task_config, demo_config]
    motion_config = LaunchConfiguration('motion_config').perform(
        context
    ).strip()
    if motion_config:
        if not os.path.isfile(motion_config):
            raise RuntimeError(
                f'motion_config is not a file: {motion_config}'
            )
        task_parameters.append(
            ParameterFile(motion_config, allow_substs=True)
        )
    task_parameters.append({
        'use_sim_time': False,
        'use_perception_pose': True,
        'perception_pose_semantics': 'handle_apex',
        'bag_pose_topic': target_topic,
        'bag_pose_frame': target_frame,
        'bag_pose_timeout': target_timeout,
        'bag_pose_max_age': 2.0,
        'use_adaptive_insertion_depth': False,
        'supervised_insertion': False,
        'autonomous_cartesian_insertion_enabled': False,
        'alignment_only_grasp': False,
        'direct_grasp_without_cartesian_alignment': True,
        'perception_lift_height': lift_height,
        'gripper_force': gripper_force,
        'gripper_pregrasp_open': gripper_pregrasp_open,
        'gripper_release_open': gripper_release_open,
        'grasp_pitch': grasp_pitch,
        'lift_pitch_offset': lift_pitch_offset,
        'reference_bag_yaw': reference_bag_yaw,
        'hold_after_lift_seconds': hold_seconds,
        'place_after_pick': platform_place,
        'return_to_zero_before_pick': ParameterValue(
            LaunchConfiguration('return_to_zero_before_pick'),
            value_type=bool,
        ),
        'zero_named_target': LaunchConfiguration('zero_named_target'),
        'return_to_grasp_before_release': not platform_place,
        'retreat_after_pick_only': False,
        'return_to_zero_after_pick': True,
        'attach_moveit_object': platform_place,
        'use_preset_place_joints': False if platform_place else True,
        'perception_guided_place_after_carry': platform_place,
        'use_gazebo_grasp_lock': False,
        'gripper_force_backend': 'piper_joint_command',
    })
    task = Node(
        package='piper_pick_demo',
        executable='pick_by_xyz',
        name='pick_takeaway_bag',
        output='screen',
        parameters=task_parameters,
    )
    return [
        LogInfo(msg=(
            f'Execution mode armed by launch token: lift={lift_height:.3f} '
            f'm, stable hold={hold_seconds:.1f} s, force='
            f'{gripper_force:.2f}, pregrasp open='
            f'{gripper_pregrasp_open:.3f} m, release open='
            f'{gripper_release_open:.3f} m. '
            f'Lift pitch offset={lift_pitch_offset:+.3f} rad. '
            f'Platform delivery={platform_place}. '
            'MoveIt plans directly to the calibrated ArUco-relative TCP '
            'close target. The former 20 mm Cartesian alignment and '
            'post-release Cartesian retraction are disabled, as are all '
            'insertion modes and adaptive insertion depths. '
            'Motion waits for the coordinator execute '
            'service and a fresh perception target.'
        )),
        TimerAction(period=start_delay, actions=[task]),
    ]


def generate_launch_description():
    demo_share = get_package_share_directory('piper_takeaway_real_demo')
    piper_demo_share = get_package_share_directory('piper_pick_demo')
    realsense_share = get_package_share_directory('realsense2_camera')

    default_demo_config = os.path.join(
        demo_share,
        'config',
        'takeaway_real_demo.yaml',
    )
    task_config = os.path.join(
        piper_demo_share,
        'config',
        'takeaway_bag_pick_real.yaml',
    )
    demo_config = ParameterFile(
        LaunchConfiguration('demo_config'),
        allow_substs=True,
    )
    active_observation_enabled = PythonExpression([
        "'", LaunchConfiguration('active_observation'),
        "'.lower() in ('true', '1', 'yes', 'on') and '",
        LaunchConfiguration('start_motion_task'),
        "'.lower() in ('true', '1', 'yes', 'on')",
    ])
    startup_safe_park_enabled = PythonExpression([
        "'", LaunchConfiguration('startup_safe_park'),
        "'.lower() in ('true', '1', 'yes', 'on') and '",
        LaunchConfiguration('start_motion_task'),
        "'.lower() in ('true', '1', 'yes', 'on')",
    ])
    camera_collision_required = PythonExpression([
        "(", active_observation_enabled, ") or (",
        startup_safe_park_enabled, ") or '",
        LaunchConfiguration('platform_place'),
        "'.lower() in ('true', '1', 'yes', 'on')",
    ])
    perception_input_topic = PythonExpression([
        "'/piper_active_observation/target' if (",
        active_observation_enabled,
        ") else '/takeaway_perception/handle_pose_base'",
    ])

    real_system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            piper_demo_share,
            'launch',
            'piper_real_system.launch.py',
        )),
        condition=IfCondition(LaunchConfiguration('start_real_system')),
        launch_arguments={
            'can_port': LaunchConfiguration('can_port'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_sim_joint_limits': LaunchConfiguration(
                'use_sim_joint_limits'
            ),
            'use_external_robot_description': 'false',
            'max_planned_joint_speed': LaunchConfiguration(
                'max_planned_joint_speed'
            ),
            'max_command_step': LaunchConfiguration('max_command_step'),
            'arm_speed_percent': LaunchConfiguration(
                'arm_speed_percent'
            ),
            'gripper_speed_percent': LaunchConfiguration(
                'gripper_speed_percent'
            ),
        }.items(),
    )
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            realsense_share,
            'launch',
            'rs_launch.py',
        )),
        condition=IfCondition(LaunchConfiguration('start_realsense')),
        launch_arguments={
            'camera_name': 'camera',
            # Keep the calibrated camera_* frame names, but isolate physical
            # image topics from Gazebo's /camera/camera/... interface.
            'camera_namespace': 'd435',
            'enable_color': 'true',
            'rgb_camera.color_profile': LaunchConfiguration(
                'color_profile'
            ),
            # ArUco pose estimation uses the calibrated RGB intrinsics and
            # marker size.  Keep depth optional so this physical demo does
            # not spend USB bandwidth on an unused stream.
            'enable_depth': LaunchConfiguration('enable_depth'),
            'align_depth.enable': LaunchConfiguration('enable_depth'),
        }.items(),
    )
    camera_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='takeaway_camera_view',
        output='screen',
        condition=IfCondition(LaunchConfiguration('show_camera_view')),
        arguments=[LaunchConfiguration('image_topic')],
    )
    detector = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'image_is_rectified': True,
            'marker_size': ParameterValue(
                LaunchConfiguration('marker_size'),
                value_type=float,
            ),
            'marker_id': ParameterValue(
                LaunchConfiguration('marker_id'),
                value_type=int,
            ),
            'reference_frame': LaunchConfiguration('camera_frame'),
            'camera_frame': LaunchConfiguration('camera_frame'),
            'marker_frame': LaunchConfiguration('marker_frame'),
        }],
        remappings=[
            ('/camera_info', LaunchConfiguration('camera_info_topic')),
            ('/image', LaunchConfiguration('image_topic')),
        ],
    )
    handle_pose = Node(
        package='piper_pick_demo',
        executable='aruco_handle_pose_node.py',
        name='aruco_handle_pose',
        output='screen',
        parameters=[demo_config, {
            'use_sim_time': False,
            'marker_id': ParameterValue(
                LaunchConfiguration('marker_id'),
                value_type=int,
            ),
            'target_frame': LaunchConfiguration('target_frame'),
        }],
    )
    platform_pose = Node(
        package='piper_pick_demo',
        executable='aruco_platform_pose_node.py',
        name='aruco_platform_pose',
        output='screen',
        condition=IfCondition(LaunchConfiguration('platform_place')),
        parameters=[demo_config, {
            'use_sim_time': False,
            'marker_id': ParameterValue(
                LaunchConfiguration('marker_id'),
                value_type=int,
            ),
            'target_frame': LaunchConfiguration('target_frame'),
            'image_topic': LaunchConfiguration('image_topic'),
        }],
    )
    pick_input = Node(
        package='piper_pick_demo',
        executable='takeaway_pick_input_node.py',
        name='takeaway_pick_input',
        output='screen',
        parameters=[task_config, demo_config, {
            'use_sim_time': False,
            'expected_frame': LaunchConfiguration('target_frame'),
            'input_pose_topic': ParameterValue(
                perception_input_topic,
                value_type=str,
            ),
            'target_pose_topic': LaunchConfiguration('target_pose_topic'),
        }],
    )
    coordinator = Node(
        package='piper_takeaway_real_demo',
        executable='takeaway_demo_coordinator',
        name='piper_takeaway_real_demo',
        output='screen',
        parameters=[demo_config, {
            'expected_frame': LaunchConfiguration('target_frame'),
            'active_observation_enabled': ParameterValue(
                active_observation_enabled,
                value_type=bool,
            ),
            'startup_safe_park_required': ParameterValue(
                startup_safe_park_enabled,
                value_type=bool,
            ),
        }],
    )
    camera_collision = Node(
        package='piper',
        executable='piper_camera_collision_model',
        name='piper_camera_collision_model',
        output='screen',
        condition=IfCondition(camera_collision_required),
        parameters=[demo_config],
    )
    active_observation = Node(
        package='piper_pick_demo',
        executable='active_observation',
        name='piper_active_observation',
        output='screen',
        condition=IfCondition(active_observation_enabled),
        parameters=[task_config, demo_config, {
            'camera_frame': LaunchConfiguration('camera_frame'),
        }],
    )
    startup_safe_park = Node(
        package='piper_pick_demo',
        executable='startup_safe_park',
        name='piper_startup_safe_park',
        output='screen',
        condition=IfCondition(startup_safe_park_enabled),
        parameters=[task_config],
    )

    arguments = [
        DeclareLaunchArgument(
            'demo_config',
            default_value=default_demo_config,
        ),
        DeclareLaunchArgument(
            'motion_config',
            default_value='',
            description=(
                'Optional pick_takeaway_bag-only parameter overlay. It is '
                'loaded after the guarded physical baseline and demo '
                'geometry, so motion profiles can be selected without '
                'duplicating calibrated perception parameters.'
            ),
        ),
        DeclareLaunchArgument('start_real_system', default_value='true'),
        DeclareLaunchArgument('start_realsense', default_value='true'),
        DeclareLaunchArgument(
            'show_camera_view',
            default_value='true',
            description=(
                'Open a live rqt_image_view window for every experiment. '
                'Set false only for a deliberately headless run.'
            ),
        ),
        DeclareLaunchArgument(
            'color_profile', default_value='640,480,6'
        ),
        DeclareLaunchArgument('enable_depth', default_value='false'),
        DeclareLaunchArgument('start_motion_task', default_value='false'),
        DeclareLaunchArgument(
            'platform_place',
            default_value='false',
            description=(
                'After dynamic carry, scan for one unambiguous ArUco 582 '
                'on a calibrated rectangular platform and place the bag. '
                'Requires a dedicated execution confirmation token.'
            ),
        ),
        DeclareLaunchArgument(
            'active_observation',
            default_value='true',
            description=(
                'Enable one guarded MoveIt scan when the marker is missing. '
                'It is effective only with start_motion_task=true.'
            ),
        ),
        DeclareLaunchArgument(
            'startup_safe_park',
            default_value='true',
            description=(
                'For a confirmed physical motion task, enable the arm, arm '
                'the guarded bridge, and collision-plan at low speed to '
                'safe_park before target search can start.'
            ),
        ),
        DeclareLaunchArgument('confirmation', default_value=''),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'max_planned_joint_speed', default_value='0.35'
        ),
        DeclareLaunchArgument('max_command_step', default_value='0.007'),
        DeclareLaunchArgument('arm_speed_percent', default_value='7.5'),
        DeclareLaunchArgument(
            'gripper_speed_percent', default_value='4.5'
        ),
        DeclareLaunchArgument(
            'use_sim_joint_limits', default_value='true'
        ),
        DeclareLaunchArgument('marker_id', default_value='582'),
        DeclareLaunchArgument('marker_size', default_value='0.05'),
        DeclareLaunchArgument(
            'image_topic',
            default_value='/d435/camera/color/image_raw',
        ),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/d435/camera/color/camera_info',
        ),
        DeclareLaunchArgument(
            'camera_frame',
            default_value='camera_color_optical_frame',
        ),
        DeclareLaunchArgument(
            'marker_frame',
            default_value='aruco_marker_582',
        ),
        DeclareLaunchArgument('target_frame', default_value='base_link'),
        DeclareLaunchArgument(
            'target_pose_topic',
            default_value='/takeaway_pick/target_pose',
        ),
        DeclareLaunchArgument('lift_height', default_value='0.05'),
        DeclareLaunchArgument('hold_seconds', default_value='10.0'),
        DeclareLaunchArgument('gripper_force', default_value='1.0'),
        DeclareLaunchArgument(
            'gripper_pregrasp_open',
            default_value='0.020',
            description=(
                'Single-jaw MoveIt opening used before approaching the bag. '
                'With the PiPER driver multiplier of 2, 0.020 m corresponds '
                'to about 40 mm total opening.'
            ),
        ),
        DeclareLaunchArgument(
            'gripper_release_open',
            default_value='0.020',
            description=(
                'Normal single-jaw opening restored after platform handle '
                'extraction. It must equal gripper_pregrasp_open; the '
                'supported platform release first uses the calibrated '
                'smaller extraction width from the motion profile.'
            ),
        ),
        # For the low real platform, select the robot-facing insertion side
        # and keep joint5 comfortably inside its physical limit.
        DeclareLaunchArgument('grasp_pitch', default_value='1.50'),
        DeclareLaunchArgument(
            'lift_pitch_offset',
            default_value='0.0',
            description=(
                'Pitch change applied while lifting. Zero keeps the '
                'alignment/closing orientation unchanged.'
            ),
        ),
        DeclareLaunchArgument(
            'reference_bag_yaw', default_value='-1.57079632679'
        ),
        DeclareLaunchArgument('target_timeout', default_value='1200.0'),
        DeclareLaunchArgument('motion_start_delay', default_value='8.0'),
        DeclareLaunchArgument(
            'return_to_zero_before_pick', default_value='false'
        ),
        DeclareLaunchArgument(
            'zero_named_target', default_value='safe_park'
        ),
    ]

    return LaunchDescription(arguments + [
        real_system,
        realsense,
        TimerAction(period=3.0, actions=[camera_view]),
        detector,
        handle_pose,
        platform_pose,
        pick_input,
        coordinator,
        TimerAction(period=2.0, actions=[camera_collision]),
        TimerAction(period=4.0, actions=[active_observation]),
        TimerAction(period=6.0, actions=[startup_safe_park]),
        OpaqueFunction(
            function=_motion_task,
            kwargs={
                'task_config': task_config,
                'demo_config': demo_config,
            },
        ),
    ])
