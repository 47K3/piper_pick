"""Launch the guarded one-command PiPER safe-disable sequence."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _existing_driver_processes(process_root=Path('/proc')):
    matches = []
    for process_directory in process_root.iterdir():
        if not process_directory.name.isdigit():
            continue
        try:
            command = (process_directory / 'cmdline').read_bytes()
        except OSError:
            continue
        text = command.replace(b'\0', b' ').decode(errors='replace')
        if 'piper_single_ctrl' in text:
            matches.append(f'pid={process_directory.name}: {text.strip()}')
    return matches


def _start_driver_if_missing(context):
    can_port = LaunchConfiguration('can_port').perform(context).strip()
    if not can_port or not (Path('/sys/class/net') / can_port).exists():
        raise RuntimeError(
            f'CAN interface {can_port or "<empty>"} does not exist. Reconnect '
            'the USB-CAN adapter, then run '
            f'"bash /home/zyw/piper_pick_ws/can_activate.sh '
            f'{can_port or "can0"} 1000000" before retrying disable.'
        )
    matches = _existing_driver_processes()
    if matches:
        return [LogInfo(
            msg='Using existing PiPER driver; no second CAN driver started.'
        )]
    gripper_multiple = LaunchConfiguration('gripper_val_mutiple')
    driver = Node(
        package='piper',
        executable='piper_single_ctrl',
        name='piper_ctrl_single_node',
        output='screen',
        parameters=[{
            'can_port': LaunchConfiguration('can_port'),
            'auto_enable': False,
            'gripper_exist': True,
            'gripper_val_mutiple': ParameterValue(
                gripper_multiple, value_type=int
            ),
        }],
        remappings=[('joint_ctrl_single', '/joint_commands')],
    )
    return [
        LogInfo(
            msg='No PiPER driver found; starting a temporary driver with '
            'auto-enable OFF.'
        ),
        driver,
    ]


def generate_launch_description():
    """Build the launch description."""
    arguments = [
        DeclareLaunchArgument('park_joint2', default_value='0.10'),
        DeclareLaunchArgument('park_joint3', default_value='-0.10'),
        DeclareLaunchArgument('park_joint5', default_value='0.35'),
        DeclareLaunchArgument('speed_percent', default_value='1.0'),
        DeclareLaunchArgument('gripper_val_mutiple', default_value='2'),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('ros_domain_id', default_value='42'),
        DeclareLaunchArgument(
            'safe_envelope_feedback_tolerance', default_value='0.005'
        ),
        DeclareLaunchArgument(
            'confirmation',
            default_value='',
            description='Must equal DISABLE_REAL_PIPER.',
        ),
        DeclareLaunchArgument(
            'command_topic', default_value='/joint_commands'
        ),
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
            'auto_start': True,
            'auto_disable_when_ready': True,
            'auto_isolate_bridge': True,
            'exit_when_finished': True,
            'disable_confirmation': LaunchConfiguration('confirmation'),
            'safe_envelope_feedback_tolerance': ParameterValue(
                LaunchConfiguration('safe_envelope_feedback_tolerance'),
                value_type=float,
            ),
        }],
    )
    stop_after_disable = RegisterEventHandler(
        OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(
                reason='One-command safe-disable process finished.'
            ))],
        )
    )
    return LaunchDescription(arguments + [
        SetEnvironmentVariable(
            'ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')
        ),
        OpaqueFunction(function=_start_driver_if_missing),
        stop_after_disable,
        node,
    ])
