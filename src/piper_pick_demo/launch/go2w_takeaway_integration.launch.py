"""Start the body-marker -> handle -> pick interface pipeline."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('piper_pick_demo')
    default_config_path = os.path.join(
        package_share, 'config', 'takeaway_perception.yaml'
    )
    config_file = ParameterFile(
        LaunchConfiguration('config_file'), allow_substs=True
    )
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool
    )

    detector = Node(
        package='aruco_ros',
        executable='single',
        name='aruco_single',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_aruco_detector')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'image_is_rectified': True,
            'marker_size': LaunchConfiguration('marker_size'),
            'marker_id': LaunchConfiguration('marker_id'),
            'reference_frame': LaunchConfiguration('camera_frame'),
            'camera_frame': LaunchConfiguration('camera_frame'),
            'marker_frame': LaunchConfiguration('marker_frame'),
        }],
        remappings=[
            ('/camera_info', LaunchConfiguration('camera_info_topic')),
            ('/image', LaunchConfiguration('image_topic')),
        ],
    )

    pose_exporter = Node(
        package='piper_pick_demo',
        executable='aruco_handle_pose_node.py',
        name='aruco_handle_pose',
        output='screen',
        parameters=[config_file, {
            'use_sim_time': use_sim_time,
            'marker_id': LaunchConfiguration('marker_id'),
            'target_frame': LaunchConfiguration('target_frame'),
        }],
    )
    pick_input = Node(
        package='piper_pick_demo',
        executable='takeaway_pick_input_node.py',
        name='takeaway_pick_input',
        output='screen',
        parameters=[config_file, {
            'use_sim_time': use_sim_time,
            'expected_frame': LaunchConfiguration('target_frame'),
        }],
    )
    go2w_gateway = Node(
        package='piper_pick_demo',
        executable='go2w_takeaway_gateway.py',
        name='go2w_takeaway',
        output='screen',
        parameters=[config_file, {'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=default_config_path
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'start_aruco_detector',
            default_value='true',
            description='Start aruco_ros single-marker detector.',
        ),
        DeclareLaunchArgument('marker_id', default_value='582'),
        DeclareLaunchArgument('marker_size', default_value='0.05'),
        DeclareLaunchArgument(
            'image_topic',
            default_value='/camera/camera/color/image_raw',
        ),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/camera/camera/color/camera_info',
        ),
        DeclareLaunchArgument(
            'camera_frame', default_value='camera_color_optical_frame'
        ),
        DeclareLaunchArgument(
            'marker_frame', default_value='aruco_marker_582'
        ),
        DeclareLaunchArgument(
            'target_frame',
            default_value='base_link',
            description=(
                'Use base_link for the standalone Piper stack and '
                'piper_base_link for unitree_go2w_agent_sdk main.'
            ),
        ),
        detector,
        pose_exporter,
        pick_input,
        go2w_gateway,
    ])
