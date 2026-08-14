"""
Start the physical PiPER driver, guarded trajectory bridge, and MoveIt.

This launch intentionally omits ros2_control's mock GenericSystem.  It also
keeps both the vendor driver and the trajectory bridge unarmed at startup.
"""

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
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _moveit_launch(package_share, filename):
    return PythonLaunchDescriptionSource(
        os.path.join(package_share, "launch", filename)
    )


def _find_existing_piper_drivers(process_root=Path("/proc")):
    """Return physical PiPER driver processes visible under a procfs root."""
    matches = []
    for process_directory in process_root.iterdir():
        if not process_directory.name.isdigit():
            continue
        try:
            command_line = (process_directory / "cmdline").read_bytes()
        except OSError:
            continue
        command = command_line.replace(b"\0", b" ").decode(
            errors="replace"
        ).strip()
        if "piper_single_ctrl" in command:
            matches.append(f"pid={process_directory.name}: {command}")
    return matches


def _reject_existing_piper_driver(_context):
    """Abort if another PiPER driver is already running."""
    matches = _find_existing_piper_drivers()

    if matches:
        details = " | ".join(matches)
        raise RuntimeError(
            "Refusing to start a second physical PiPER driver. Stop the "
            "existing driver with Ctrl+C, verify it has exited, and launch "
            f"again. Existing process: {details}"
        )

    return [LogInfo(msg="Preflight passed: no existing PiPER driver found.")]


def generate_launch_description():
    moveit_share = get_package_share_directory(
        "piper_with_gripper_moveit"
    )

    can_port = LaunchConfiguration("can_port")
    use_rviz = LaunchConfiguration("use_rviz")
    use_sim_joint_limits = LaunchConfiguration("use_sim_joint_limits")
    gripper_multiple = LaunchConfiguration("gripper_val_mutiple")
    external_description = LaunchConfiguration(
        "use_external_robot_description"
    )

    driver = Node(
        package="piper",
        executable="piper_single_ctrl",
        name="piper_ctrl_single_node",
        output="screen",
        # The vendor driver logs seven values for every 50 Hz command at INFO.
        # That can block its feedback timer and trip the guarded bridge while
        # a physical trajectory is active.  Keep operational faults visible
        # while suppressing per-sample command logging.
        ros_arguments=["--log-level", "warn"],
        parameters=[{
            "can_port": can_port,
            # Never auto-enable a physical arm from a launch file.
            "auto_enable": False,
            "gripper_exist": True,
            "gripper_val_mutiple": ParameterValue(
                gripper_multiple, value_type=int
            ),
        }],
        remappings=[
            ("joint_ctrl_single", "/joint_commands"),
        ],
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
            "publish_rate_hz": ParameterValue(
                LaunchConfiguration("bridge_rate_hz"), value_type=float
            ),
            "feedback_timeout": ParameterValue(
                LaunchConfiguration("feedback_timeout"), value_type=float
            ),
            "max_start_error": ParameterValue(
                LaunchConfiguration("max_start_error"), value_type=float
            ),
            "max_tracking_error": ParameterValue(
                LaunchConfiguration("max_tracking_error"), value_type=float
            ),
            "max_planned_joint_speed": ParameterValue(
                LaunchConfiguration("max_planned_joint_speed"),
                value_type=float,
            ),
            "max_command_step": ParameterValue(
                LaunchConfiguration("max_command_step"), value_type=float
            ),
            "arm_speed_percent": ParameterValue(
                LaunchConfiguration("arm_speed_percent"), value_type=float
            ),
            "gripper_speed_percent": ParameterValue(
                LaunchConfiguration("gripper_speed_percent"),
                value_type=float,
            ),
            "default_gripper_effort": ParameterValue(
                LaunchConfiguration("default_gripper_effort"),
                value_type=float,
            ),
            "max_gripper_effort": 3.0,
        }],
    )

    # Real 2026-08-04 eye-in-hand calibration for link6 -> camera_link.
    # The RealSense driver owns the optical child frames below camera_link.
    wrist_camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="piper_wrist_to_camera",
        condition=UnlessCondition(external_description),
        arguments=[
            LaunchConfiguration("camera_x"),
            LaunchConfiguration("camera_y"),
            LaunchConfiguration("camera_z"),
            LaunchConfiguration("camera_qx"),
            LaunchConfiguration("camera_qy"),
            LaunchConfiguration("camera_qz"),
            LaunchConfiguration("camera_qw"),
            "link6",
            "camera_link",
        ],
    )

    moveit_actions = [
        IncludeLaunchDescription(
            _moveit_launch(
                moveit_share, "static_virtual_joint_tfs.launch.py"
            ),
            condition=UnlessCondition(external_description),
        ),
        IncludeLaunchDescription(
            _moveit_launch(moveit_share, "rsp.launch.py"),
            condition=UnlessCondition(external_description),
        ),
        IncludeLaunchDescription(
            _moveit_launch(moveit_share, "move_group_real.launch.py"),
            condition=UnlessCondition(use_sim_joint_limits),
        ),
        IncludeLaunchDescription(
            _moveit_launch(moveit_share, "move_group.launch.py"),
            condition=IfCondition(use_sim_joint_limits),
        ),
        IncludeLaunchDescription(
            _moveit_launch(moveit_share, "moveit_rviz.launch.py"),
            condition=IfCondition(use_rviz),
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument("can_port", default_value="can0"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "use_sim_joint_limits",
            default_value="false",
            description=(
                "Load the wider randomized-Gazebo planning envelope. The "
                "physical trajectory bridge continues to enforce hardware "
                "limits before forwarding any trajectory."
            ),
        ),
        DeclareLaunchArgument(
            "use_external_robot_description",
            default_value="false",
            description=(
                "Use the Go2-Piper project's combined robot_state_publisher "
                "and calibrated link6->camera TF instead of publishing a "
                "second model/TF tree."
            ),
        ),
        DeclareLaunchArgument("gripper_val_mutiple", default_value="2"),
        DeclareLaunchArgument("bridge_rate_hz", default_value="50.0"),
        # The PiPER SDK normally publishes much faster than this, but CAN/SDK
        # delivery has shown occasional healthy gaps around 0.33 s on the real
        # system.  Keep stale-feedback locking enabled while avoiding false
        # locks between consecutive observation waypoints.
        DeclareLaunchArgument("feedback_timeout", default_value="0.50"),
        DeclareLaunchArgument("max_start_error", default_value="0.03"),
        DeclareLaunchArgument("max_tracking_error", default_value="0.20"),
        DeclareLaunchArgument(
            "max_planned_joint_speed", default_value="0.35"
        ),
        DeclareLaunchArgument("max_command_step", default_value="0.007"),
        DeclareLaunchArgument("arm_speed_percent", default_value="5.0"),
        DeclareLaunchArgument("camera_x", default_value="-0.095132495458"),
        DeclareLaunchArgument("camera_y", default_value="0.012920259279"),
        DeclareLaunchArgument("camera_z", default_value="0.054793960284"),
        DeclareLaunchArgument("camera_qx", default_value="-0.005204711301"),
        DeclareLaunchArgument("camera_qy", default_value="-0.546972678233"),
        DeclareLaunchArgument("camera_qz", default_value="0.027921389254"),
        DeclareLaunchArgument("camera_qw", default_value="0.836668510384"),
        DeclareLaunchArgument(
            "gripper_speed_percent", default_value="3.0"
        ),
        DeclareLaunchArgument(
            "default_gripper_effort", default_value="1.0"
        ),
        OpaqueFunction(function=_reject_existing_piper_driver),
        LogInfo(msg=(
            "REAL ROBOT SYSTEM: driver auto-enable is OFF and trajectory "
            "execution is LOCKED. No mock ros2_control system is started."
        )),
        driver,
        bridge,
        wrist_camera_tf,
        TimerAction(period=1.0, actions=moveit_actions),
    ])
