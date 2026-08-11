#!/usr/bin/env python3
"""
Safety-gated FollowJointTrajectory bridge for a physical PiPER arm.

The vendor ROS node uses a JointState topic as its command transport.  This
bridge keeps that transport separate from the standard /joint_states feedback
topic, exposes the two trajectory actions expected by MoveIt, and rejects
execution until an operator explicitly arms it.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Iterable

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String
from std_srvs.srv import SetBool
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from piper_msgs.msg import PiperStatusMsg


ARM_JOINTS = tuple(f'joint{index}' for index in range(1, 7))
MODEL_GRIPPER = 'joint7'
DRIVER_GRIPPER = 'gripper'

JOINT_LIMITS = {
    'joint1': (-2.6179, 2.6179),
    'joint2': (0.0, 3.14),
    'joint3': (-2.967, 0.0),
    'joint4': (-1.745, 1.745),
    'joint5': (-1.22, 1.22),
    'joint6': (-2.09439, 2.09439),
    MODEL_GRIPPER: (0.0, 0.04),
}


def duration_seconds(duration) -> float:
    """Convert a ROS duration-like value to seconds."""
    return float(duration.sec) + float(duration.nanosec) * 1.0e-9


def finite_values(values: Iterable[float]) -> bool:
    """Return true only when every supplied value is finite."""
    return all(math.isfinite(float(value)) for value in values)


def max_abs_error(left: Iterable[float], right: Iterable[float]) -> float:
    """Return the largest element-wise absolute difference."""
    left_values = tuple(float(value) for value in left)
    right_values = tuple(float(value) for value in right)
    if len(left_values) != len(right_values) or not left_values:
        return math.inf
    return max(
        abs(left_value - right_value)
        for left_value, right_value in zip(left_values, right_values)
    )


def interpolate_positions(
    start: Iterable[float],
    target: Iterable[float],
    fraction: float,
) -> list[float]:
    """Linearly interpolate two equal-length joint vectors."""
    start_values = tuple(float(value) for value in start)
    target_values = tuple(float(value) for value in target)
    if len(start_values) != len(target_values):
        raise ValueError('Joint vectors must have equal lengths.')
    bounded_fraction = min(1.0, max(0.0, float(fraction)))
    return [
        start_value + bounded_fraction * (target_value - start_value)
        for start_value, target_value in zip(start_values, target_values)
    ]


def positions_within_limits(
    names: Iterable[str],
    positions: Iterable[float],
    margin: float = 0.0,
) -> bool:
    """Validate a named joint vector against PiPER/MoveIt limits."""
    names_tuple = tuple(names)
    positions_tuple = tuple(float(value) for value in positions)
    if len(names_tuple) != len(positions_tuple):
        return False
    if not finite_values(positions_tuple):
        return False
    for name, value in zip(names_tuple, positions_tuple):
        if name not in JOINT_LIMITS:
            return False
        lower, upper = JOINT_LIMITS[name]
        if value < lower - margin or value > upper + margin:
            return False
    return True


def speed_within_limit(
    required_speed: float,
    speed_limit: float,
    numerical_tolerance: float = 1.0e-9,
) -> bool:
    """Compare a planned speed with its limit without float-boundary noise."""
    required = float(required_speed)
    limit = float(speed_limit)
    tolerance = float(numerical_tolerance)
    return (
        finite_values((required, limit, tolerance))
        and required >= 0.0
        and limit > 0.0
        and tolerance >= 0.0
        and required <= limit + tolerance
    )


def gripper_settle_tolerance(
    target: float,
    nominal_tolerance: float,
    max_open_tolerance: float,
) -> float:
    """Use calibrated saturation tolerance for near-max-open plans.

    MoveIt may finish a named ``open`` plan slightly below the exact joint
    limit.  The final point observed on the real system was 0.039916 m for a
    0.040000 m target.  A narrow 1 mm command band recognizes that plan while
    leaving the 0.0329 m carton-hold target on the strict nominal tolerance.
    """
    maximum = JOINT_LIMITS[MODEL_GRIPPER][1]
    max_open_command_band = min(0.001, float(nominal_tolerance))
    if float(target) >= maximum - max_open_command_band - 1.0e-9:
        return float(max_open_tolerance)
    return float(nominal_tolerance)


def monotonic_gripper_path(
    current: float,
    planned: Iterable[float],
    numerical_tolerance: float = 1.0e-6,
) -> bool:
    """Reject gripper paths that overshoot and return to their final target."""
    start = float(current)
    values = tuple(float(value) for value in planned)
    tolerance = float(numerical_tolerance)
    if (
        not values
        or not finite_values((start, tolerance, *values))
        or tolerance < 0.0
    ):
        return False

    target = values[-1]
    previous = start
    if target > start + tolerance:
        for value in values:
            if value < previous - tolerance or value > target + tolerance:
                return False
            previous = value
        return True
    if target < start - tolerance:
        for value in values:
            if value > previous + tolerance or value < target - tolerance:
                return False
            previous = value
        return True
    return all(abs(value - target) <= tolerance for value in values)


class RealTrajectoryBridge(Node):
    """Expose MoveIt trajectory actions while enforcing physical safeguards."""

    def __init__(self) -> None:
        super().__init__('piper_real_trajectory_bridge')

        self.declare_parameter('feedback_topic', '/joint_states_feedback')
        self.declare_parameter('command_topic', '/joint_commands')
        self.declare_parameter('arm_status_topic', '/arm_status')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('feedback_timeout', 0.25)
        self.declare_parameter('max_start_error', 0.03)
        self.declare_parameter('max_tracking_error', 0.20)
        self.declare_parameter('goal_tolerance', 0.03)
        self.declare_parameter('gripper_goal_tolerance', 0.004)
        self.declare_parameter('gripper_max_open_goal_tolerance', 0.007)
        self.declare_parameter('goal_time_tolerance', 5.0)
        self.declare_parameter('max_planned_joint_speed', 0.35)
        self.declare_parameter('max_planned_gripper_speed', 0.04)
        self.declare_parameter('max_command_step', 0.007)
        self.declare_parameter('max_gripper_command_step', 0.001)
        self.declare_parameter('arm_speed_percent', 5.0)
        self.declare_parameter('gripper_speed_percent', 3.0)
        self.declare_parameter('gripper_hold_speed_percent', 1.0)
        self.declare_parameter('gripper_val_mutiple', 2)
        self.declare_parameter('default_gripper_effort', 1.0)
        self.declare_parameter('max_gripper_effort', 3.0)

        self.feedback_topic = self._string_parameter('feedback_topic')
        self.command_topic = self._string_parameter('command_topic')
        self.arm_status_topic = self._string_parameter('arm_status_topic')
        self.publish_rate_hz = self._positive_float('publish_rate_hz')
        self.feedback_timeout = self._positive_float('feedback_timeout')
        self.max_start_error = self._positive_float('max_start_error')
        self.max_tracking_error = self._positive_float(
            'max_tracking_error'
        )
        self.goal_tolerance = self._positive_float('goal_tolerance')
        self.gripper_goal_tolerance = self._positive_float(
            'gripper_goal_tolerance'
        )
        self.gripper_max_open_goal_tolerance = self._positive_float(
            'gripper_max_open_goal_tolerance'
        )
        self.goal_time_tolerance = self._positive_float(
            'goal_time_tolerance'
        )
        self.max_planned_joint_speed = self._positive_float(
            'max_planned_joint_speed'
        )
        self.max_planned_gripper_speed = self._positive_float(
            'max_planned_gripper_speed'
        )
        self.max_command_step = self._positive_float('max_command_step')
        self.max_gripper_command_step = self._positive_float(
            'max_gripper_command_step'
        )
        self.arm_speed_percent = self._bounded_float(
            'arm_speed_percent', 1.0, 100.0
        )
        self.gripper_speed_percent = self._bounded_float(
            'gripper_speed_percent', 1.0, 100.0
        )
        self.gripper_hold_speed_percent = self._bounded_float(
            'gripper_hold_speed_percent', 1.0, 100.0
        )
        self.gripper_val_mutiple = self._int_parameter(
            'gripper_val_mutiple'
        )
        self.default_gripper_effort = self._bounded_float(
            'default_gripper_effort', 0.5, 3.0
        )
        self.max_gripper_effort = self._bounded_float(
            'max_gripper_effort', 0.5, 3.0
        )
        if self.gripper_val_mutiple < 1:
            raise ValueError('gripper_val_mutiple must be at least 1.')
        if self.gripper_max_open_goal_tolerance < self.gripper_goal_tolerance:
            raise ValueError(
                'gripper_max_open_goal_tolerance must be at least '
                'gripper_goal_tolerance.'
            )

        self._state_lock = threading.RLock()
        self._execution_enabled = False
        self._active_group: str | None = None
        self._feedback_monotonic = 0.0
        self._arm_positions: list[float] | None = None
        self._gripper_position = 0.0
        self._arm_status: PiperStatusMsg | None = None
        self._last_commanded_arm: list[float] | None = None
        self._gripper_hold_enabled = False
        self._gripper_hold_position = 0.0
        self._gripper_hold_effort = self.default_gripper_effort
        self._latched_state = 'LOCKED_STARTUP'

        callback_group = ReentrantCallbackGroup()
        self._command_publisher = self.create_publisher(
            JointState, self.command_topic, 10
        )
        self._joint_state_publisher = self.create_publisher(
            JointState, '/joint_states', 10
        )
        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._bridge_status_publisher = self.create_publisher(
            String, '~/status', status_qos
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
        self.create_subscription(
            Float64MultiArray,
            '~/gripper_hold_command',
            self._gripper_hold_callback,
            10,
            callback_group=callback_group,
        )
        self.create_service(
            SetBool,
            '~/set_execution_enabled',
            self._set_execution_enabled_callback,
            callback_group=callback_group,
        )
        self.create_service(
            Trigger,
            '~/yield_command_output',
            self._yield_command_output_callback,
            callback_group=callback_group,
        )
        self.create_service(
            Trigger,
            '~/release_gripper_hold',
            self._release_gripper_hold_callback,
            callback_group=callback_group,
        )

        self._arm_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            execute_callback=self._execute_arm,
            goal_callback=self._arm_goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=callback_group,
        )
        self._gripper_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory',
            execute_callback=self._execute_gripper,
            goal_callback=self._gripper_goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=callback_group,
        )

        self.create_timer(
            0.05, self._safety_timer, callback_group=callback_group
        )
        self.create_timer(
            0.10, self._gripper_hold_timer, callback_group=callback_group
        )
        self._publish_bridge_status('Startup lock is active.')
        self.get_logger().warning(
            'Physical trajectory bridge started LOCKED. No motion command '
            'will be forwarded until set_execution_enabled is called.'
        )

    def _string_parameter(self, name: str) -> str:
        value = self.get_parameter(name).value
        if not isinstance(value, str) or not value:
            raise ValueError(f'{name} must be a non-empty string.')
        return value

    def _positive_float(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be finite and positive.')
        return value

    def _bounded_float(self, name: str, lower: float, upper: float) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value < lower or value > upper:
            raise ValueError(f'{name} must be in [{lower}, {upper}].')
        return value

    def _int_parameter(self, name: str) -> int:
        value = self.get_parameter(name).value
        if isinstance(value, bool):
            raise ValueError(f'{name} must be an integer.')
        return int(value)

    def _feedback_callback(self, message: JointState) -> None:
        if len(message.name) != len(message.position):
            self.get_logger().error('Rejected malformed physical feedback.')
            return
        positions = dict(zip(message.name, message.position))
        if not all(name in positions for name in ARM_JOINTS):
            self.get_logger().error('Physical feedback is missing arm joints.')
            return
        gripper_name = (
            DRIVER_GRIPPER
            if DRIVER_GRIPPER in positions
            else MODEL_GRIPPER
        )
        if gripper_name not in positions:
            self.get_logger().error('Physical feedback is missing gripper.')
            return
        arm_positions = [float(positions[name]) for name in ARM_JOINTS]
        physical_gripper = float(positions[gripper_name])
        if not finite_values(arm_positions + [physical_gripper]):
            self.get_logger().error('Physical feedback contains NaN/Inf.')
            return

        model_gripper = physical_gripper / self.gripper_val_mutiple
        with self._state_lock:
            self._arm_positions = arm_positions
            self._gripper_position = model_gripper
            self._feedback_monotonic = time.monotonic()

        standard = JointState()
        standard.header.stamp = self.get_clock().now().to_msg()
        standard.name = list(ARM_JOINTS) + [MODEL_GRIPPER]
        standard.position = arm_positions + [model_gripper]
        standard.velocity = self._standard_feedback_vector(
            message.name, message.velocity, divide_gripper=True
        )
        standard.effort = self._standard_feedback_vector(
            message.name, message.effort, divide_gripper=False
        )
        self._joint_state_publisher.publish(standard)

    def _standard_feedback_vector(
        self,
        names: Iterable[str],
        values: Iterable[float],
        divide_gripper: bool,
    ) -> list[float]:
        names_tuple = tuple(names)
        values_tuple = tuple(float(value) for value in values)
        if len(names_tuple) != len(values_tuple):
            return []
        mapping = dict(zip(names_tuple, values_tuple))
        arm = [mapping.get(name, 0.0) for name in ARM_JOINTS]
        gripper = mapping.get(
            DRIVER_GRIPPER, mapping.get(MODEL_GRIPPER, 0.0)
        )
        if divide_gripper:
            gripper /= self.gripper_val_mutiple
        return arm + [gripper]

    def _arm_status_callback(self, message: PiperStatusMsg) -> None:
        should_lock = False
        with self._state_lock:
            self._arm_status = message
            if (
                self._execution_enabled
                and not self._arm_status_normal_locked()
            ):
                self._execution_enabled = False
                self._latched_state = 'LOCKED_ARM_FAULT'
                should_lock = True
        if should_lock:
            self.get_logger().error(
                'Bridge locked because arm_status or err_code became abnormal.'
            )
            self._publish_current_hold()
            self._publish_bridge_status('Arm status became abnormal.')

    def _gripper_hold_callback(self, message: Float64MultiArray) -> None:
        if len(message.data) != 3 or not finite_values(message.data):
            self.get_logger().error(
                'Gripper hold command must be [enable, position, effort].'
            )
            return
        enable = message.data[0] >= 0.5
        position = float(message.data[1])
        effort = abs(float(message.data[2]))
        if not enable:
            with self._state_lock:
                self._gripper_hold_enabled = False
            return
        if not positions_within_limits([MODEL_GRIPPER], [position]):
            self.get_logger().error('Rejected out-of-range gripper hold.')
            return
        with self._state_lock:
            if not self._can_execute_locked():
                return
            self._gripper_hold_enabled = True
            self._gripper_hold_position = position
            self._gripper_hold_effort = min(
                max(0.5, effort), self.max_gripper_effort
            )

    def _set_execution_enabled_callback(self, request, response):
        if request.data:
            with self._state_lock:
                if self._command_publisher is None:
                    response.success = False
                    response.message = (
                        'Command output was yielded for shutdown; restart '
                        'the real system before arming again.'
                    )
                    return response
                if self._active_group is not None:
                    response.success = False
                    response.message = 'A trajectory is active; cannot arm.'
                    return response
                if not self._feedback_fresh_locked():
                    response.success = False
                    response.message = 'Physical joint feedback is stale.'
                    return response
                if not self._arm_status_normal_locked():
                    response.success = False
                    response.message = 'Arm status is unavailable or abnormal.'
                    return response
                self._execution_enabled = True
                self._last_commanded_arm = list(self._arm_positions)
                self._latched_state = 'ARMED'
            self._publish_bridge_status('Operator armed trajectory execution.')
            self.get_logger().warning(
                'TRAJECTORY EXECUTION ARMED: accepted MoveIt goals can move '
                'the physical robot.'
            )
            response.success = True
            response.message = 'Trajectory execution armed.'
            return response

        with self._state_lock:
            if self._gripper_hold_enabled:
                response.success = False
                response.message = (
                    'Gripper hold is active. Externally support the object, '
                    'then call release_gripper_hold before locking.'
                )
                return response
            self._execution_enabled = False
            self._latched_state = 'LOCKED_BY_OPERATOR'
        self._publish_current_hold()
        self._publish_bridge_status('Operator locked trajectory execution.')
        response.success = True
        response.message = 'Bridge locked; current pose hold sent.'
        return response

    def _release_gripper_hold_callback(self, _request, response):
        with self._state_lock:
            if self._active_group is not None:
                response.success = False
                response.message = 'A trajectory is active; release rejected.'
                return response
            if not self._gripper_hold_enabled:
                response.success = True
                response.message = 'Gripper hold was already inactive.'
                return response
            self._gripper_hold_enabled = False
        self._publish_current_hold()
        self._publish_bridge_status(
            'Operator released the latched gripper hold after support.'
        )
        response.success = True
        response.message = (
            'Latched hold cleared; the gripper was NOT opened. Use an '
            'inspected gripper-open trajectory while the object is supported.'
        )
        return response

    def _yield_command_output_callback(self, _request, response):
        with self._state_lock:
            if self._execution_enabled or self._active_group is not None:
                response.success = False
                response.message = 'Lock the idle bridge before yielding.'
                return response
            if self._gripper_hold_enabled:
                response.success = False
                response.message = (
                    'Gripper hold is active; externally support the object '
                    'and lock the bridge first.'
                )
                return response
            publisher = self._command_publisher
            if publisher is None:
                response.success = True
                response.message = 'Command output was already yielded.'
                return response
            self._command_publisher = None
            self._latched_state = 'LOCKED_OUTPUT_YIELDED'
        self.destroy_publisher(publisher)
        self._publish_bridge_status(
            'Command output yielded to the safe-disable node.'
        )
        response.success = True
        response.message = (
            'Command publisher destroyed; safe-disable may take ownership.'
        )
        return response

    def _safety_timer(self) -> None:
        should_lock = False
        with self._state_lock:
            if self._execution_enabled and not self._feedback_fresh_locked():
                self._execution_enabled = False
                self._latched_state = 'LOCKED_STALE_FEEDBACK'
                should_lock = True
        if should_lock:
            self.get_logger().error(
                'Bridge locked because physical feedback became stale.'
            )
            self._publish_bridge_status('Physical feedback became stale.')

    def _gripper_hold_timer(self) -> None:
        with self._state_lock:
            if (
                not self._gripper_hold_enabled
                or not self._can_execute_locked()
                or self._active_group == 'arm'
            ):
                return
            arm = list(self._arm_positions)
            position = self._gripper_hold_position
            effort = self._gripper_hold_effort
        self._publish_driver_command(
            arm,
            position,
            effort,
            self.gripper_hold_speed_percent,
        )

    def _arm_goal_callback(self, request) -> GoalResponse:
        return self._goal_callback(request, 'arm')

    def _gripper_goal_callback(self, request) -> GoalResponse:
        return self._goal_callback(request, 'gripper')

    def _goal_callback(self, request, group: str) -> GoalResponse:
        expected_names = ARM_JOINTS if group == 'arm' else (MODEL_GRIPPER,)
        valid, reason = self._validate_trajectory(
            request.trajectory, expected_names, group
        )
        atomic_gripper_handoff = False
        with self._state_lock:
            if not self._can_execute_locked():
                reason = 'Bridge is locked or feedback/status is unsafe.'
                valid = False
            elif self._active_group is not None:
                reason = f'{self._active_group} trajectory is already active.'
                valid = False
            if valid:
                if group == 'gripper' and self._gripper_hold_enabled:
                    # Keep the final physical hold command active until a
                    # fully validated position trajectory owns the action
                    # slot.  Clearing the latch here avoids an uncontrolled
                    # release gap and lets execution seed its limiter from
                    # the measured finger position.
                    self._gripper_hold_enabled = False
                    atomic_gripper_handoff = True
                self._active_group = group
        if not valid:
            self.get_logger().error(
                f'Rejected {group} goal: {reason}'
            )
            return GoalResponse.REJECT
        if atomic_gripper_handoff:
            self.get_logger().warning(
                'Accepted physical gripper trajectory with atomic handoff '
                'from the latched grasp hold.'
            )
        else:
            self.get_logger().warning(
                f'Accepted physical {group} trajectory.'
            )
        return GoalResponse.ACCEPT

    def _validate_trajectory(self, trajectory, expected_names, group):
        names = tuple(trajectory.joint_names)
        if len(names) != len(set(names)) or set(names) != set(expected_names):
            return False, f'Expected exactly {expected_names}; got {names}.'
        if not trajectory.points:
            return False, 'Trajectory has no points.'

        index_by_name = {name: names.index(name) for name in expected_names}
        previous_time = -1.0
        previous_positions = None
        first_positions = None
        ordered_points = []
        for point_index, point in enumerate(trajectory.points):
            if len(point.positions) != len(names):
                return False, 'A trajectory point has incomplete positions.'
            ordered = [
                point.positions[index_by_name[name]]
                for name in expected_names
            ]
            if not positions_within_limits(expected_names, ordered):
                violations = []
                for name, value in zip(expected_names, ordered):
                    lower, upper = JOINT_LIMITS.get(
                        name, (math.nan, math.nan)
                    )
                    if (not math.isfinite(float(value)) or
                            value < lower or value > upper):
                        violations.append(
                            f'{name}={value:.6f} outside '
                            f'[{lower:.6f}, {upper:.6f}]'
                        )
                detail = '; '.join(violations) or 'unknown joint/value'
                return False, (
                    f'Trajectory point {point_index} violates joint limits: '
                    f'{detail}.'
                )
            point_time = duration_seconds(point.time_from_start)
            if point_time < 0.0 or point_time <= previous_time:
                return False, 'time_from_start must increase strictly.'
            if previous_positions is not None:
                delta_time = point_time - previous_time
                required_speed = (
                    max_abs_error(ordered, previous_positions) / delta_time
                )
                speed_limit = (
                    self.max_planned_joint_speed
                    if group == 'arm'
                    else self.max_planned_gripper_speed
                )
                if not speed_within_limit(required_speed, speed_limit):
                    return False, (
                        f'Trajectory requires {required_speed:.3f} joint '
                        'units/s, above '
                        f'{speed_limit:.3f}.'
                    )
            if first_positions is None:
                first_positions = ordered
            ordered_points.append(ordered)
            previous_positions = ordered
            previous_time = point_time

        with self._state_lock:
            if group == 'arm':
                if self._arm_positions is None:
                    return False, 'Physical arm feedback is unavailable.'
                current = list(self._arm_positions)
            else:
                current = [self._gripper_position]
        if group == 'gripper' and not monotonic_gripper_path(
            current[0],
            (point[0] for point in ordered_points),
        ):
            return False, (
                'Gripper trajectory must move monotonically to its final '
                'target; intermediate overshoot is forbidden.'
            )
        start_error = max_abs_error(first_positions, current)
        tolerance = (
            self.max_start_error
            if group == 'arm'
            else self.gripper_goal_tolerance * 2.0
        )
        if start_error > tolerance:
            return False, (
                f'Trajectory start error {start_error:.4f} exceeds '
                f'{tolerance:.4f}.'
            )
        return True, 'ok'

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_arm(self, goal_handle):
        return self._execute_trajectory(goal_handle, 'arm')

    def _execute_gripper(self, goal_handle):
        return self._execute_trajectory(goal_handle, 'gripper')

    def _execute_trajectory(self, goal_handle, group: str):
        result = FollowJointTrajectory.Result()
        trajectory = goal_handle.request.trajectory
        names = tuple(trajectory.joint_names)
        expected_names = ARM_JOINTS if group == 'arm' else (MODEL_GRIPPER,)
        indices = [names.index(name) for name in expected_names]
        points = [
            (
                duration_seconds(point.time_from_start),
                [float(point.positions[index]) for index in indices],
            )
            for point in trajectory.points
        ]
        start_time = time.monotonic()
        # Seed the per-cycle command limiter from measured hardware feedback,
        # not from the trajectory's first point.  They are normally nearly
        # identical, but an explicitly bounded recovery from a small encoder
        # overshoot must still obey max_command_step on its first cycle.
        with self._state_lock:
            last_command = (
                list(self._arm_positions)
                if group == 'arm'
                else [self._gripper_position]
            )
        period = 1.0 / self.publish_rate_hz

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._publish_current_hold()
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = (
                        'Canceled and current-pose hold sent.'
                    )
                    return result
                with self._state_lock:
                    if not self._can_execute_locked():
                        return self._abort_result(
                            goal_handle,
                            result,
                            'Bridge locked during trajectory.',
                        )
                    actual = (
                        list(self._arm_positions)
                        if group == 'arm'
                        else [self._gripper_position]
                    )

                elapsed = time.monotonic() - start_time
                desired = self._sample_trajectory(points, elapsed)
                maximum_step = (
                    self.max_command_step
                    if group == 'arm'
                    else self.max_gripper_command_step
                )
                command = self._limit_command_step(
                    last_command, desired, maximum_step
                )
                tracking_error = max_abs_error(command, actual)
                if tracking_error > self.max_tracking_error:
                    self._lock_for_tracking_error(tracking_error)
                    return self._abort_result(
                        goal_handle,
                        result,
                        f'Tracking error {tracking_error:.4f} exceeded limit.',
                    )

                if group == 'arm':
                    with self._state_lock:
                        gripper = self._gripper_position
                        effort = self.default_gripper_effort
                        if self._gripper_hold_enabled:
                            gripper = self._gripper_hold_position
                            effort = self._gripper_hold_effort
                    self._publish_driver_command(
                        command,
                        gripper,
                        effort,
                        self.arm_speed_percent,
                    )
                    with self._state_lock:
                        self._last_commanded_arm = list(command)
                else:
                    with self._state_lock:
                        arm = list(self._arm_positions)
                    self._publish_driver_command(
                        arm,
                        command[0],
                        self.default_gripper_effort,
                        self.gripper_speed_percent,
                    )

                self._publish_action_feedback(
                    goal_handle, expected_names, desired, actual
                )
                last_command = command
                if elapsed >= points[-1][0]:
                    break
                time.sleep(period)

            goal = points[-1][1]
            settle_deadline = time.monotonic() + self.goal_time_tolerance
            tolerance = self.goal_tolerance
            if group == 'gripper':
                tolerance = gripper_settle_tolerance(
                    goal[0],
                    self.gripper_goal_tolerance,
                    self.gripper_max_open_goal_tolerance,
                )
            while rclpy.ok() and time.monotonic() < settle_deadline:
                if goal_handle.is_cancel_requested:
                    self._publish_current_hold()
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = (
                        'Canceled while settling; current-pose hold sent.'
                    )
                    return result
                with self._state_lock:
                    if not self._can_execute_locked():
                        return self._abort_result(
                            goal_handle,
                            result,
                            'Bridge locked while settling.',
                        )
                    actual = (
                        list(self._arm_positions)
                        if group == 'arm'
                        else [self._gripper_position]
                    )
                if max_abs_error(goal, actual) <= tolerance:
                    goal_handle.succeed()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = 'Physical trajectory completed.'
                    return result
                if group == 'arm':
                    with self._state_lock:
                        gripper = self._gripper_position
                        effort = self.default_gripper_effort
                        if self._gripper_hold_enabled:
                            gripper = self._gripper_hold_position
                            effort = self._gripper_hold_effort
                    self._publish_driver_command(
                        goal,
                        gripper,
                        effort,
                        self.arm_speed_percent,
                    )
                else:
                    with self._state_lock:
                        arm = list(self._arm_positions)
                    self._publish_driver_command(
                        arm,
                        goal[0],
                        self.default_gripper_effort,
                        self.gripper_speed_percent,
                    )
                time.sleep(period)

            return self._abort_result(
                goal_handle,
                result,
                f'Goal tolerance {tolerance:.4f} was not reached.',
            )
        finally:
            with self._state_lock:
                self._active_group = None

    def _sample_trajectory(self, points, elapsed: float) -> list[float]:
        if elapsed <= points[0][0]:
            return list(points[0][1])
        for index in range(1, len(points)):
            end_time, end_positions = points[index]
            if elapsed <= end_time:
                start_time, start_positions = points[index - 1]
                fraction = (elapsed - start_time) / (end_time - start_time)
                return interpolate_positions(
                    start_positions, end_positions, fraction
                )
        return list(points[-1][1])

    def _limit_command_step(
        self, previous, desired, maximum_step
    ) -> list[float]:
        limited = []
        for old, target in zip(previous, desired):
            delta = min(
                maximum_step,
                max(-maximum_step, target - old),
            )
            limited.append(old + delta)
        return limited

    def _publish_action_feedback(
        self, goal_handle, names, desired, actual
    ) -> None:
        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = self.get_clock().now().to_msg()
        feedback.joint_names = list(names)
        feedback.desired = JointTrajectoryPoint()
        feedback.actual = JointTrajectoryPoint()
        feedback.error = JointTrajectoryPoint()
        feedback.desired.positions = list(desired)
        feedback.actual.positions = list(actual)
        feedback.error.positions = [
            desired_value - actual_value
            for desired_value, actual_value in zip(desired, actual)
        ]
        goal_handle.publish_feedback(feedback)

    def _publish_driver_command(
        self,
        arm_positions,
        gripper_position: float,
        gripper_effort: float,
        speed_percent: float,
    ) -> None:
        with self._state_lock:
            publisher = self._command_publisher
        if publisher is None:
            return
        if not positions_within_limits(
            ARM_JOINTS, arm_positions, margin=0.05
        ):
            self.get_logger().error('Internal arm command violated limits.')
            return
        if not positions_within_limits(
            [MODEL_GRIPPER], [gripper_position]
        ):
            self.get_logger().error(
                'Internal gripper command violated limits.'
            )
            return
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(ARM_JOINTS) + [DRIVER_GRIPPER]
        message.position = list(arm_positions) + [float(gripper_position)]
        message.velocity = [0.0] * 6 + [float(speed_percent)]
        message.effort = [0.0] * 6 + [
            min(max(0.5, abs(gripper_effort)), self.max_gripper_effort)
        ]
        publisher.publish(message)

    def _publish_current_hold(self) -> None:
        with self._state_lock:
            if self._arm_positions is None:
                return
            arm = list(self._arm_positions)
            gripper = self._gripper_position
            effort = self.default_gripper_effort
            if self._gripper_hold_enabled:
                gripper = self._gripper_hold_position
                effort = self._gripper_hold_effort
        self._publish_driver_command(
            arm, gripper, effort, 1.0
        )

    def _lock_for_tracking_error(self, error: float) -> None:
        with self._state_lock:
            self._execution_enabled = False
            self._latched_state = 'LOCKED_TRACKING_ERROR'
        self._publish_current_hold()
        self._publish_bridge_status(
            f'Tracking error {error:.4f} exceeded limit.'
        )

    def _abort_result(self, goal_handle, result, message: str):
        self._publish_current_hold()
        goal_handle.abort()
        result.error_code = (
            FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
        )
        result.error_string = message
        self.get_logger().error(message)
        return result

    def _feedback_fresh_locked(self) -> bool:
        return (
            self._arm_positions is not None
            and time.monotonic() - self._feedback_monotonic
            <= self.feedback_timeout
        )

    def _arm_status_normal_locked(self) -> bool:
        return (
            self._arm_status is not None
            and self._arm_status.arm_status == 0
            and self._arm_status.err_code == 0
        )

    def _can_execute_locked(self) -> bool:
        return (
            self._execution_enabled
            and self._feedback_fresh_locked()
            and self._arm_status_normal_locked()
        )

    def _publish_bridge_status(self, detail: str) -> None:
        with self._state_lock:
            payload = {
                'state': self._latched_state,
                'execution_enabled': self._execution_enabled,
                'feedback_fresh': self._feedback_fresh_locked(),
                'arm_status_normal': self._arm_status_normal_locked(),
                'active_group': self._active_group,
                'gripper_hold_enabled': self._gripper_hold_enabled,
                'gripper_feedback_model_position': self._gripper_position,
                'gripper_hold_model_position': self._gripper_hold_position,
                'gripper_val_mutiple': self.gripper_val_mutiple,
                'detail': detail,
            }
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self._bridge_status_publisher.publish(message)

    def destroy_node(self):
        self._arm_action_server.destroy()
        self._gripper_action_server.destroy()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RealTrajectoryBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
