"""Start one physical PiPER, a locked trajectory bridge, MoveIt, and RViz."""

import os
from pathlib import Path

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
from launch_ros.parameter_descriptions import ParameterValue


def _existing_driver_processes(process_root=Path("/proc")):
    matches = []
    for process_directory in process_root.iterdir():
        if not process_directory.name.isdigit():
            continue
        try:
            command = (process_directory / "cmdline").read_bytes()
        except OSError:
            continue
        text = command.replace(b"\0", b" ").decode(errors="replace")
        if "piper_single_ctrl" in text:
            matches.append(f"pid={process_directory.name}: {text.strip()}")
    return matches


def _reject_second_driver(_context):
    matches = _existing_driver_processes()
    if matches:
        raise RuntimeError(
            "Another physical piper_single_ctrl is already running. Stop it "
            "before opening CAN again. " + " | ".join(matches)
        )
    return [LogInfo(msg="Preflight PASS: no other PiPER driver process found.")]


def _validate_gripper_multiplier(context):
    value = LaunchConfiguration("gripper_val_mutiple").perform(context)
    try:
        multiplier = int(value)
    except ValueError as exc:
        raise RuntimeError("gripper_val_mutiple must be the integer 2") from exc
    if multiplier != 2:
        raise RuntimeError(
            "This real-carton model and its gap calibration require "
            "gripper_val_mutiple:=2"
        )
    return [LogInfo(msg="Preflight PASS: gripper command multiplier is 2.")]


def _moveit_source(package_share, filename):
    return PythonLaunchDescriptionSource(
        os.path.join(package_share, "launch", filename)
    )


def generate_launch_description():
    moveit_share = get_package_share_directory("piper_with_gripper_moveit")
    gripper_multiple = LaunchConfiguration("gripper_val_mutiple")

    driver = Node(
        package="piper",
        executable="piper_single_ctrl",
        name="piper_ctrl_single_node",
        output="screen",
        parameters=[{
            "can_port": LaunchConfiguration("can_port"),
            "auto_enable": False,
            "gripper_exist": True,
            "gripper_val_mutiple": ParameterValue(
                gripper_multiple, value_type=int
            ),
        }],
        remappings=[("joint_ctrl_single", "/joint_commands")],
    )

    bridge = Node(
        package="piper",
        executable="piper_real_trajectory_bridge",
        name="piper_real_trajectory_bridge",
        output="screen",
        parameters=[{
            "feedback_topic": "/joint_states_feedback",
            "command_topic": "/joint_commands",
            "arm_status_topic": "/arm_status",
            "gripper_val_mutiple": ParameterValue(
                gripper_multiple, value_type=int
            ),
            "publish_rate_hz": 50.0,
            "feedback_timeout": 0.25,
            "max_start_error": 0.03,
            "max_tracking_error": 0.20,
            "gripper_max_open_goal_tolerance": 0.007,
            "max_planned_joint_speed": 0.35,
            "max_command_step": 0.007,
            "max_gripper_command_step": 0.001,
            "arm_speed_percent": 5.0,
            "gripper_speed_percent": 3.0,
            "gripper_hold_speed_percent": 1.0,
            "default_gripper_effort": 0.8,
            "max_gripper_effort": 3.0,
        }],
    )

    moveit_actions = [
        IncludeLaunchDescription(
            _moveit_source(moveit_share, "static_virtual_joint_tfs.launch.py")
        ),
        IncludeLaunchDescription(_moveit_source(moveit_share, "rsp.launch.py")),
        IncludeLaunchDescription(
            _moveit_source(moveit_share, "move_group.launch.py")
        ),
        IncludeLaunchDescription(
            _moveit_source(moveit_share, "moveit_rviz.launch.py"),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument("can_port", default_value="can0"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("gripper_val_mutiple", default_value="2"),
        OpaqueFunction(function=_reject_second_driver),
        OpaqueFunction(function=_validate_gripper_multiplier),
        LogInfo(msg=(
            "REAL PiPER: auto-enable is OFF; trajectory bridge starts LOCKED; "
            "no Gazebo or mock ros2_control hardware is launched."
        )),
        driver,
        bridge,
        TimerAction(period=1.0, actions=moveit_actions),
    ])
