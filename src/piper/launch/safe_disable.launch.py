"""Launch the operator-confirmed PiPER safe disable node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Build the launch description."""
    arguments = [
        DeclareLaunchArgument('park_joint2', default_value='0.10'),
        DeclareLaunchArgument('park_joint3', default_value='-0.10'),
        DeclareLaunchArgument('park_joint5', default_value='0.35'),
        DeclareLaunchArgument('speed_percent', default_value='1.0'),
        DeclareLaunchArgument('gripper_val_mutiple', default_value='2'),
        DeclareLaunchArgument('command_topic', default_value='/joint_states'),
    ]
    node = Node(
        package='piper',
        executable='piper_safe_disable',
        name='piper_safe_disable_node',
        output='screen',
        parameters=[{
            'park_joint2': ParameterValue(
                LaunchConfiguration('park_joint2'), value_type=float
            ),
            'park_joint3': ParameterValue(
                LaunchConfiguration('park_joint3'), value_type=float
            ),
            'park_joint5': ParameterValue(
                LaunchConfiguration('park_joint5'), value_type=float
            ),
            'speed_percent': ParameterValue(
                LaunchConfiguration('speed_percent'), value_type=float
            ),
            'gripper_val_mutiple': ParameterValue(
                LaunchConfiguration('gripper_val_mutiple'), value_type=int
            ),
            'command_topic': LaunchConfiguration('command_topic'),
        }],
    )
    return LaunchDescription(arguments + [node])
