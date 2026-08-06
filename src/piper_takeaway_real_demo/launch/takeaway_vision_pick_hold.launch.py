"""Run D435 ArUco recognition and one real PiPER pick/lift/hold cycle."""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue


EXECUTION_CONFIRMATION = 'MOVE_REAL_PIPER_VISION_PICK_HOLD'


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


def _motion_task(context, task_config, demo_config):
    if not _boolean(context, 'start_motion_task'):
        return [LogInfo(msg=(
            'Observation mode: MoveIt pick task is not started. Recognition '
            'and coordinates remain available.'
        ))]

    confirmation = LaunchConfiguration('confirmation').perform(context)
    if confirmation != EXECUTION_CONFIRMATION:
        raise RuntimeError(
            'Physical vision pick is blocked. Pass confirmation:='
            f'{EXECUTION_CONFIRMATION} only for the execution run.'
        )

    lift_height = _finite_float(context, 'lift_height')
    hold_seconds = _finite_float(context, 'hold_seconds')
    gripper_force = _finite_float(context, 'gripper_force')
    gripper_open = _finite_float(context, 'gripper_open')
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
    if not 0.005 <= gripper_open <= 0.035:
        raise RuntimeError('gripper_open must be in [0.005, 0.035] m')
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
    task = Node(
        package='piper_pick_demo',
        executable='pick_by_xyz',
        name='pick_takeaway_bag',
        output='screen',
        parameters=[task_config, demo_config, {
            'use_sim_time': False,
            'use_perception_pose': True,
            'perception_pose_semantics': 'handle_center',
            'bag_pose_topic': target_topic,
            'bag_pose_frame': target_frame,
            'bag_pose_timeout': target_timeout,
            'bag_pose_max_age': 2.0,
            'perception_lift_height': lift_height,
            'gripper_force': gripper_force,
            'gripper_open': gripper_open,
            'grasp_pitch': grasp_pitch,
            'lift_pitch_offset': lift_pitch_offset,
            'reference_bag_yaw': reference_bag_yaw,
            'hold_after_lift_seconds': hold_seconds,
            'place_after_pick': False,
            'return_to_zero_before_pick': ParameterValue(
                LaunchConfiguration('return_to_zero_before_pick'),
                value_type=bool,
            ),
            'zero_named_target': LaunchConfiguration('zero_named_target'),
            'return_to_grasp_before_release': True,
            'retreat_after_pick_only': True,
            'return_to_zero_after_pick': True,
            'attach_moveit_object': False,
            'use_gazebo_grasp_lock': False,
            'gripper_force_backend': 'piper_joint_command',
        }],
    )
    return [
        LogInfo(msg=(
            f'Execution mode armed by launch token: lift={lift_height:.3f} '
            f'm, stable hold={hold_seconds:.1f} s, force='
            f'{gripper_force:.2f}, gripper open={gripper_open:.3f} m. '
            f'Lift pitch offset={lift_pitch_offset:+.3f} rad. '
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
    pick_input = Node(
        package='piper_pick_demo',
        executable='takeaway_pick_input_node.py',
        name='takeaway_pick_input',
        output='screen',
        parameters=[demo_config, {
            'use_sim_time': False,
            'expected_frame': LaunchConfiguration('target_frame'),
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
        }],
    )

    arguments = [
        DeclareLaunchArgument(
            'demo_config',
            default_value=default_demo_config,
        ),
        DeclareLaunchArgument('start_real_system', default_value='true'),
        DeclareLaunchArgument('start_realsense', default_value='true'),
        DeclareLaunchArgument(
            'color_profile', default_value='640,480,6'
        ),
        DeclareLaunchArgument('enable_depth', default_value='false'),
        DeclareLaunchArgument('start_motion_task', default_value='false'),
        DeclareLaunchArgument('confirmation', default_value=''),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'use_sim_joint_limits', default_value='false'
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
            'gripper_open',
            default_value='0.020',
            description=(
                'Single-jaw MoveIt opening command. With the PiPER driver '
                'multiplier of 2, 0.020 m corresponds to about 40 mm total '
                'reported gripper opening.'
            ),
        ),
        # For the low real platform, select the robot-facing insertion side
        # and keep joint5 comfortably inside its physical limit.
        DeclareLaunchArgument('grasp_pitch', default_value='2.30'),
        DeclareLaunchArgument(
            'lift_pitch_offset',
            default_value='-0.10',
            description=(
                'Pitch change applied while lifting. The negative 0.10 rad '
                'default was verified in the 5 cm physical lift trial.'
            ),
        ),
        DeclareLaunchArgument(
            'reference_bag_yaw', default_value='-1.57079632679'
        ),
        DeclareLaunchArgument('target_timeout', default_value='600.0'),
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
        detector,
        handle_pose,
        pick_input,
        coordinator,
        OpaqueFunction(
            function=_motion_task,
            kwargs={
                'task_config': task_config,
                'demo_config': demo_config,
            },
        ),
    ])
