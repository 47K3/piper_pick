#!/usr/bin/env python3
"""Locked-by-default MoveIt Servo output bridge for a physical PiPER arm."""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Iterable

import rclpy
from piper_msgs.msg import PiperStatusMsg
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory

from piper.real_trajectory_bridge import ARM_JOINTS
from piper.real_trajectory_bridge import DRIVER_GRIPPER
from piper.real_trajectory_bridge import JOINT_LIMITS
from piper.real_trajectory_bridge import MODEL_GRIPPER
from piper.real_trajectory_bridge import finite_values
from piper.real_trajectory_bridge import max_abs_error


def clamp_to_joint_limits(
    names: Iterable[str],
    positions: Iterable[float],
    accepted_margin: float,
) -> list[float] | None:
    """Validate near hard limits and clamp small encoder noise."""
    names_tuple = tuple(names)
    values = tuple(float(value) for value in positions)
    if len(names_tuple) != len(values) or not finite_values(values):
        return None
    result = []
    for name, value in zip(names_tuple, values):
        limits = JOINT_LIMITS.get(name)
        if limits is None:
            return None
        lower, upper = limits
        if value < lower - accepted_margin or value > upper + accepted_margin:
            return None
        result.append(min(upper, max(lower, value)))
    return result


def ordered_servo_positions(
    trajectory: JointTrajectory,
    accepted_margin: float,
) -> list[float] | None:
    """Extract an ordered six-axis target from a Servo JointTrajectory."""
    names = tuple(trajectory.joint_names)
    if len(names) != len(set(names)) or set(names) != set(ARM_JOINTS):
        return None
    if not trajectory.points:
        return None
    point = trajectory.points[-1]
    if len(point.positions) != len(names):
        return None
    mapping = dict(zip(names, point.positions))
    ordered = [mapping[name] for name in ARM_JOINTS]
    return clamp_to_joint_limits(ARM_JOINTS, ordered, accepted_margin)


def piper_status_is_safe(message: PiperStatusMsg | None) -> bool:
    """Validate all status fields relevant to continuous physical motion."""
    if message is None:
        return False
    flags = (
        message.joint_1_angle_limit,
        message.joint_2_angle_limit,
        message.joint_3_angle_limit,
        message.joint_4_angle_limit,
        message.joint_5_angle_limit,
        message.joint_6_angle_limit,
        message.communication_status_joint_1,
        message.communication_status_joint_2,
        message.communication_status_joint_3,
        message.communication_status_joint_4,
        message.communication_status_joint_5,
        message.communication_status_joint_6,
    )
    mode_safe = message.ctrl_mode in (1, 2)
    teaching_stopped = message.teach_status != 1
    return all((
        mode_safe,
        teaching_stopped,
        message.arm_status == 0,
        message.err_code == 0,
        not any(flags),
    ))


class ServoSafetyBridge(Node):
    """Validate Servo samples before converting them to vendor JointState."""

    def __init__(self) -> None:
        super().__init__('piper_servo_safety_bridge')
        self.declare_parameter(
            'trajectory_topic', '/piper_servo/joint_trajectory'
        )
        self.declare_parameter('feedback_topic', '/joint_states_feedback')
        self.declare_parameter('arm_status_topic', '/arm_status')
        self.declare_parameter('command_topic', '/joint_commands')
        self.declare_parameter(
            'debug_command_topic', '/piper_servo/validated_joint_commands'
        )
        self.declare_parameter('dry_run', True)
        self.declare_parameter('feedback_timeout', 0.25)
        self.declare_parameter('command_timeout', 0.15)
        self.declare_parameter('maximum_command_step', 0.003)
        self.declare_parameter('maximum_tracking_error', 0.05)
        self.declare_parameter('joint_limit_noise_margin', 0.01)
        self.declare_parameter('speed_percent', 1.0)
        self.declare_parameter('gripper_val_mutiple', 2)
        self.declare_parameter('default_gripper_effort', 1.0)
        self.declare_parameter('watchdog_rate_hz', 50.0)

        self.trajectory_topic = self._string_parameter('trajectory_topic')
        self.feedback_topic = self._string_parameter('feedback_topic')
        self.arm_status_topic = self._string_parameter('arm_status_topic')
        self.command_topic = self._string_parameter('command_topic')
        self.debug_command_topic = self._string_parameter(
            'debug_command_topic'
        )
        self.dry_run = self._bool_parameter('dry_run')
        self.feedback_timeout = self._positive_float('feedback_timeout')
        self.command_timeout = self._positive_float('command_timeout')
        self.maximum_command_step = self._positive_float(
            'maximum_command_step'
        )
        self.maximum_tracking_error = self._positive_float(
            'maximum_tracking_error'
        )
        self.joint_limit_noise_margin = self._positive_float(
            'joint_limit_noise_margin'
        )
        self.speed_percent = self._bounded_float(
            'speed_percent', 1.0, 5.0
        )
        self.default_gripper_effort = self._bounded_float(
            'default_gripper_effort', 0.5, 3.0
        )
        self.gripper_val_mutiple = self._positive_int(
            'gripper_val_mutiple'
        )
        watchdog_rate = self._positive_float('watchdog_rate_hz')

        self._state_lock = threading.RLock()
        self._execution_enabled = False
        self._state = 'DRY_RUN_LOCKED' if self.dry_run else 'LOCKED_STARTUP'
        self._feedback_positions: list[float] | None = None
        self._gripper_position = 0.0
        self._feedback_monotonic = 0.0
        self._arm_status: PiperStatusMsg | None = None
        self._arm_status_monotonic = 0.0
        self._latest_servo_target: list[float] | None = None
        self._servo_command_monotonic = 0.0
        self._last_command: list[float] | None = None
        self._rejected_commands = 0

        callback_group = ReentrantCallbackGroup()
        self._physical_publisher = None
        if not self.dry_run:
            self._physical_publisher = self.create_publisher(
                JointState, self.command_topic, 10
            )
        self._debug_publisher = self.create_publisher(
            JointState, self.debug_command_topic, 10
        )
        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._status_publisher = self.create_publisher(
            String, '~/status', status_qos
        )
        self.create_subscription(
            JointTrajectory,
            self.trajectory_topic,
            self._trajectory_callback,
            10,
            callback_group=callback_group,
        )
        self.create_subscription(
            JointState,
            self.feedback_topic,
            self._feedback_callback,
            20,
            callback_group=callback_group,
        )
        self.create_subscription(
            PiperStatusMsg,
            self.arm_status_topic,
            self._arm_status_callback,
            20,
            callback_group=callback_group,
        )
        self.create_service(
            SetBool,
            '~/set_execution_enabled',
            self._set_execution_enabled_callback,
            callback_group=callback_group,
        )
        self.create_timer(
            1.0 / watchdog_rate,
            self._watchdog_callback,
            callback_group=callback_group,
        )
        self.create_timer(0.5, self._publish_status)
        self._publish_status()
        mode = 'DRY-RUN' if self.dry_run else 'PHYSICAL'
        self.get_logger().warning(
            f'PiPER Servo bridge started {mode} and LOCKED. Continuous '
            'commands require explicit operator arming.'
        )

    def _string_parameter(self, name: str) -> str:
        value = self.get_parameter(name).value
        if not isinstance(value, str) or not value:
            raise ValueError(f'{name} must be a non-empty string.')
        return value

    def _bool_parameter(self, name: str) -> bool:
        value = self.get_parameter(name).value
        if not isinstance(value, bool):
            raise ValueError(f'{name} must be a boolean.')
        return value

    def _positive_float(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be finite and positive.')
        return value

    def _bounded_float(self, name: str, lower: float, upper: float) -> float:
        value = self._positive_float(name)
        if value < lower or value > upper:
            raise ValueError(f'{name} must be in [{lower}, {upper}].')
        return value

    def _positive_int(self, name: str) -> int:
        value = self.get_parameter(name).value
        if isinstance(value, bool) or int(value) < 1:
            raise ValueError(f'{name} must be a positive integer.')
        return int(value)

    def _feedback_callback(self, message: JointState) -> None:
        if len(message.name) != len(message.position):
            return
        mapping = dict(zip(message.name, message.position))
        if not all(name in mapping for name in ARM_JOINTS):
            return
        gripper_name = (
            DRIVER_GRIPPER if DRIVER_GRIPPER in mapping else MODEL_GRIPPER
        )
        if gripper_name not in mapping:
            return
        arm = [float(mapping[name]) for name in ARM_JOINTS]
        gripper = float(mapping[gripper_name]) / self.gripper_val_mutiple
        if not finite_values(arm + [gripper]):
            return
        with self._state_lock:
            self._feedback_positions = arm
            self._gripper_position = gripper
            self._feedback_monotonic = time.monotonic()

    def _arm_status_callback(self, message: PiperStatusMsg) -> None:
        should_lock = False
        with self._state_lock:
            self._arm_status = message
            self._arm_status_monotonic = time.monotonic()
            if self._execution_enabled and not piper_status_is_safe(message):
                self._execution_enabled = False
                self._state = 'LOCKED_ARM_FAULT'
                should_lock = True
        if should_lock:
            self.get_logger().error('Servo bridge locked on arm fault.')
            self._publish_current_hold()
            self._publish_status()

    def _trajectory_callback(self, message: JointTrajectory) -> None:
        target = ordered_servo_positions(
            message, self.joint_limit_noise_margin
        )
        if target is None:
            self._reject_and_lock('LOCKED_INVALID_SERVO_COMMAND')
            return
        with self._state_lock:
            self._latest_servo_target = target
            self._servo_command_monotonic = time.monotonic()
            if not self._execution_enabled:
                return
            feedback = (
                list(self._feedback_positions)
                if self._feedback_positions is not None
                else None
            )
            previous = (
                list(self._last_command)
                if self._last_command is not None
                else feedback
            )
        if feedback is None or previous is None:
            self._reject_and_lock('LOCKED_FEEDBACK_UNAVAILABLE')
            return
        if max_abs_error(previous, feedback) > self.maximum_tracking_error:
            self._reject_and_lock('LOCKED_TRACKING_ERROR')
            return
        if max_abs_error(previous, target) > self.maximum_command_step:
            self._reject_and_lock('LOCKED_COMMAND_STEP')
            return
        self._publish_driver_command(target)
        with self._state_lock:
            self._last_command = list(target)

    def _feedback_fresh_locked(self, now: float) -> bool:
        feedback_exists = self._feedback_positions is not None
        feedback_age = now - self._feedback_monotonic
        return feedback_exists and feedback_age <= self.feedback_timeout

    def _arm_status_fresh_and_safe_locked(self, now: float) -> bool:
        status_age = now - self._arm_status_monotonic
        return (
            status_age <= self.feedback_timeout
            and piper_status_is_safe(self._arm_status)
        )

    def _servo_command_fresh_locked(self, now: float) -> bool:
        target_exists = self._latest_servo_target is not None
        command_age = now - self._servo_command_monotonic
        return target_exists and command_age <= self.command_timeout

    def _set_execution_enabled_callback(self, request, response):
        if not request.data:
            with self._state_lock:
                self._execution_enabled = False
                self._state = (
                    'DRY_RUN_LOCKED_BY_OPERATOR'
                    if self.dry_run
                    else 'LOCKED_BY_OPERATOR'
                )
            self._publish_current_hold()
            self._publish_status()
            response.success = True
            response.message = 'Servo bridge locked; current hold emitted.'
            return response

        now = time.monotonic()
        with self._state_lock:
            if not self._feedback_fresh_locked(now):
                response.success = False
                response.message = 'Physical joint feedback is stale.'
                return response
            if not self._arm_status_fresh_and_safe_locked(now):
                response.success = False
                response.message = 'PiPER status is stale or unsafe.'
                return response
            if not self._servo_command_fresh_locked(now):
                response.success = False
                response.message = 'MoveIt Servo command is stale.'
                return response
            clamped_feedback = clamp_to_joint_limits(
                ARM_JOINTS,
                self._feedback_positions,
                self.joint_limit_noise_margin,
            )
            if clamped_feedback is None:
                response.success = False
                response.message = 'Current joints violate hard limits.'
                return response

        if not self.dry_run:
            publisher_count = self.count_publishers(self.command_topic)
            subscriber_count = self.count_subscribers(self.command_topic)
            if publisher_count != 1 or subscriber_count != 1:
                response.success = False
                response.message = (
                    'Physical command ownership must be exactly one publisher '
                    'and one subscriber; got '
                    f'{publisher_count}/{subscriber_count}.'
                )
                return response

        with self._state_lock:
            self._execution_enabled = True
            self._last_command = list(clamped_feedback)
            self._state = 'DRY_RUN_ARMED' if self.dry_run else 'ARMED'
        self._publish_status()
        response.success = True
        response.message = (
            'Dry-run Servo validation armed; no physical publisher exists.'
            if self.dry_run
            else 'Physical Servo command forwarding armed.'
        )
        return response

    def _watchdog_callback(self) -> None:
        now = time.monotonic()
        with self._state_lock:
            if not self._execution_enabled:
                return
            feedback_fresh = self._feedback_fresh_locked(now)
            status_safe = self._arm_status_fresh_and_safe_locked(now)
            command_fresh = self._servo_command_fresh_locked(now)
        if not feedback_fresh:
            self._reject_and_lock('LOCKED_STALE_FEEDBACK')
        elif not status_safe:
            self._reject_and_lock('LOCKED_ARM_FAULT')
        elif not command_fresh:
            self._reject_and_lock('LOCKED_COMMAND_TIMEOUT')

    def _reject_and_lock(self, state: str) -> None:
        with self._state_lock:
            was_enabled = self._execution_enabled
            self._execution_enabled = False
            self._state = state
            self._rejected_commands += 1
        if was_enabled:
            self.get_logger().error(f'Servo bridge safety lock: {state}')
            self._publish_current_hold()
        self._publish_status()

    def _publish_driver_command(self, arm_positions: list[float]) -> None:
        with self._state_lock:
            gripper = self._gripper_position
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(ARM_JOINTS) + [DRIVER_GRIPPER]
        message.position = list(arm_positions) + [gripper]
        message.velocity = [0.0] * 6 + [self.speed_percent]
        message.effort = [0.0] * 6 + [self.default_gripper_effort]
        self._debug_publisher.publish(message)
        if self._physical_publisher is not None:
            self._physical_publisher.publish(message)

    def _publish_current_hold(self) -> None:
        with self._state_lock:
            feedback = (
                list(self._feedback_positions)
                if self._feedback_positions is not None
                else None
            )
        if feedback is None:
            return
        hold = clamp_to_joint_limits(
            ARM_JOINTS, feedback, self.joint_limit_noise_margin
        )
        if hold is not None:
            self._publish_driver_command(hold)

    def _publish_status(self) -> None:
        now = time.monotonic()
        with self._state_lock:
            payload = {
                'state': self._state,
                'dry_run': self.dry_run,
                'execution_enabled': self._execution_enabled,
                'feedback_fresh': self._feedback_fresh_locked(now),
                'arm_status_safe': self._arm_status_fresh_and_safe_locked(now),
                'servo_command_fresh': self._servo_command_fresh_locked(now),
                'rejected_commands': self._rejected_commands,
                'physical_command_publisher': (
                    self._physical_publisher is not None
                ),
                'latest_servo_target': self._latest_servo_target,
                'last_forwarded_command': self._last_command,
            }
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self._status_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ServoSafetyBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
