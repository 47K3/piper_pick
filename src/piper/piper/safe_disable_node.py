#!/usr/bin/env python3
"""Guarded one-command safe-disable node for a PiPER arm."""

from enum import Enum
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from piper_msgs.msg import PiperStatusMsg
from piper_msgs.srv import Enable


JOINT_NAMES = [
    'joint1',
    'joint2',
    'joint3',
    'joint4',
    'joint5',
    'joint6',
]
AUTO_DISABLE_TOKEN = 'DISABLE_REAL_PIPER'


class DisableState(Enum):
    """Internal state of the guarded disable sequence."""

    IDLE = 'IDLE'
    ISOLATING = 'ISOLATING'
    PREPARING = 'PREPARING'
    READY = 'READY'
    DISABLING = 'DISABLING'
    DISABLED = 'DISABLED'
    ERROR = 'ERROR'


def in_safe_envelope(positions, feedback_margin=0.0):
    """Check the low-risk range with an optional small feedback margin."""
    margin = float(feedback_margin)
    if not math.isfinite(margin) or margin < 0.0:
        return False
    return (
        -margin <= positions['joint2'] < 0.1745 + margin
        and -0.1745 - margin < positions['joint3'] <= margin
        and 0.2094 - margin < positions['joint5'] < 0.7854 + margin
    )


def valid_joint_target(positions):
    """Check that all six targets are finite and within SDK limits."""
    limits = {
        'joint1': (-2.6179, 2.6179),
        'joint2': (0.0, 3.14),
        'joint3': (-2.967, 0.0),
        'joint4': (-1.745, 1.745),
        'joint5': (-1.22, 1.22),
        'joint6': (-2.09439, 2.09439),
    }
    return all(
        math.isfinite(positions[name])
        and limits[name][0] <= positions[name] <= limits[name][1]
        for name in JOINT_NAMES
    )


def finite_joint_positions(positions):
    """Return whether all six feedback positions are finite numbers."""
    return all(math.isfinite(positions[name]) for name in JOINT_NAMES)


def valid_disable_confirmation(value):
    """Require the exact physical-disable authorization token."""
    return str(value) == AUTO_DISABLE_TOKEN


class SafeDisableNode(Node):
    """Take command ownership, park slowly, and disable after validation."""

    def __init__(self):
        """Initialize ROS interfaces and the guarded state machine."""
        super().__init__('piper_safe_disable_node')

        self.declare_parameter('feedback_topic', '/joint_states_feedback')
        self.declare_parameter('status_topic', '/arm_status')
        self.declare_parameter('command_topic', '/joint_states')
        self.declare_parameter('enable_service', '/enable_srv')
        self.declare_parameter('park_joint2', 0.10)
        self.declare_parameter('park_joint3', -0.10)
        self.declare_parameter('park_joint5', 0.35)
        self.declare_parameter('speed_percent', 1.0)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('position_tolerance', 0.01)
        self.declare_parameter('ready_drift_tolerance', 0.03)
        self.declare_parameter('stable_duration', 1.0)
        self.declare_parameter('feedback_timeout', 0.5)
        self.declare_parameter('prepare_timeout', 30.0)
        self.declare_parameter('disable_timeout', 8.0)
        self.declare_parameter('gripper_val_mutiple', 2)
        self.declare_parameter('gripper_effort', 0.5)
        self.declare_parameter('require_start_in_safe_envelope', True)
        self.declare_parameter('safe_envelope_feedback_tolerance', 0.005)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('auto_disable_when_ready', False)
        self.declare_parameter('auto_isolate_bridge', True)
        self.declare_parameter('exit_when_finished', True)
        self.declare_parameter('disable_confirmation', '')
        self.declare_parameter('startup_discovery_delay', 1.0)
        self.declare_parameter('startup_timeout', 10.0)

        self.feedback_topic = self._string_parameter('feedback_topic')
        self.status_topic = self._string_parameter('status_topic')
        self.command_topic = self._string_parameter('command_topic')
        self.enable_service_name = self._string_parameter('enable_service')
        self.park_joint2 = self._float_parameter('park_joint2')
        self.park_joint3 = self._float_parameter('park_joint3')
        self.park_joint5 = self._float_parameter('park_joint5')
        self.speed_percent = self._float_parameter('speed_percent')
        self.publish_rate = self._float_parameter('publish_rate')
        self.position_tolerance = self._float_parameter('position_tolerance')
        self.ready_drift_tolerance = self._float_parameter(
            'ready_drift_tolerance'
        )
        self.stable_duration = self._float_parameter('stable_duration')
        self.feedback_timeout = self._float_parameter('feedback_timeout')
        self.prepare_timeout = self._float_parameter('prepare_timeout')
        self.disable_timeout = self._float_parameter('disable_timeout')
        self.gripper_val_mutiple = self._int_parameter(
            'gripper_val_mutiple'
        )
        self.gripper_effort = self._float_parameter('gripper_effort')
        self.require_safe_start = self.get_parameter(
            'require_start_in_safe_envelope'
        ).value
        self.safe_envelope_feedback_tolerance = self._float_parameter(
            'safe_envelope_feedback_tolerance'
        )
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.auto_disable_when_ready = bool(
            self.get_parameter('auto_disable_when_ready').value
        )
        self.auto_isolate_bridge = bool(
            self.get_parameter('auto_isolate_bridge').value
        )
        self.exit_when_finished = bool(
            self.get_parameter('exit_when_finished').value
        )
        self.disable_confirmation = self._string_parameter(
            'disable_confirmation'
        )
        self.startup_discovery_delay = self._float_parameter(
            'startup_discovery_delay'
        )
        self.startup_timeout = self._float_parameter('startup_timeout')

        self._validate_parameters()

        transient_qos = QoSProfile(depth=1)
        transient_qos.reliability = ReliabilityPolicy.RELIABLE
        transient_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.command_publisher = self.create_publisher(
            JointState, self.command_topic, 10
        )
        self.status_publisher = self.create_publisher(
            String, '~/status', transient_qos
        )
        self.ready_publisher = self.create_publisher(
            Bool, '~/ready', transient_qos
        )

        self.create_subscription(
            JointState, self.feedback_topic, self._feedback_callback, 10
        )
        self.create_subscription(
            PiperStatusMsg, self.status_topic, self._arm_status_callback, 10
        )

        self.enable_client = self.create_client(
            Enable, self.enable_service_name
        )
        self.bridge_lock_client = self.create_client(
            SetBool,
            '/piper_real_trajectory_bridge/set_execution_enabled',
        )
        self.bridge_yield_client = self.create_client(
            Trigger,
            '/piper_real_trajectory_bridge/yield_command_output',
        )
        self.create_service(Trigger, '~/prepare', self._prepare_callback)
        self.create_service(SetBool, '~/confirm', self._confirm_callback)
        self.create_service(Trigger, '~/cancel', self._cancel_callback)

        self.state = DisableState.IDLE
        self.detail = 'Waiting for a prepare request; arm remains unchanged.'
        self.feedback_positions = None
        self.feedback_gripper = 0.0
        self.feedback_received_at = None
        self.arm_status = None
        self.arm_status_received_at = None
        self.target_positions = None
        self.target_gripper = 0.0
        self.prepare_started_at = None
        self.stable_since = None
        self.disable_started_at = None
        self.disable_future = None
        self.auto_sequence_started_at = time.monotonic()
        self.isolation_started_at = None
        self.isolation_phase = None
        self.bridge_lock_future = None
        self.bridge_yield_future = None

        self.timer = self.create_timer(
            1.0 / self.publish_rate, self._timer_callback
        )
        self._publish_state()
        if self.auto_start:
            self.get_logger().warning(
                'ONE-COMMAND PHYSICAL DISABLE: the bridge will be locked, '
                'command output yielded, the arm parked slowly, and motors '
                'disabled automatically. Keep clear; gravity settling is '
                'possible after disable.'
            )
        else:
            self.get_logger().warning(
                'Manual safe-disable mode; call prepare and then confirm.'
            )

    def _string_parameter(self, name):
        return str(self.get_parameter(name).value)

    def _float_parameter(self, name):
        return float(self.get_parameter(name).value)

    def _int_parameter(self, name):
        return int(self.get_parameter(name).value)

    def _validate_parameters(self):
        candidate = {
            'joint1': 0.0,
            'joint2': self.park_joint2,
            'joint3': self.park_joint3,
            'joint4': 0.0,
            'joint5': self.park_joint5,
            'joint6': 0.0,
        }
        if not in_safe_envelope(candidate):
            raise ValueError(
                'Parking J2/J3/J5 must satisfy 0<=J2<0.1745, '
                '-0.1745<J3<=0 and 0.2094<J5<0.7854 radians.'
            )
        if not 1.0 <= self.speed_percent <= 10.0:
            raise ValueError('speed_percent must be between 1 and 10.')
        if self.publish_rate < 10.0:
            raise ValueError('publish_rate must be at least 10 Hz.')
        if self.position_tolerance <= 0.0:
            raise ValueError('position_tolerance must be positive.')
        if self.ready_drift_tolerance < self.position_tolerance:
            raise ValueError(
                'ready_drift_tolerance must not be smaller than '
                'position_tolerance.'
            )
        if self.gripper_val_mutiple < 1:
            raise ValueError('gripper_val_mutiple must be at least 1.')
        if not 0.0 <= self.safe_envelope_feedback_tolerance <= 0.01:
            raise ValueError(
                'safe_envelope_feedback_tolerance must be in [0, 0.01] rad.'
            )
        if self.auto_start != self.auto_disable_when_ready:
            raise ValueError(
                'auto_start and auto_disable_when_ready must be enabled '
                'together.'
            )
        if self.auto_start and not valid_disable_confirmation(
            self.disable_confirmation
        ):
            raise ValueError(
                f'Automatic physical disable requires '
                f'disable_confirmation={AUTO_DISABLE_TOKEN}.'
            )
        if not 0.5 <= self.startup_discovery_delay <= 5.0:
            raise ValueError('startup_discovery_delay must be in [0.5, 5] s.')
        if self.startup_timeout <= self.startup_discovery_delay:
            raise ValueError(
                'startup_timeout must exceed startup_discovery_delay.'
            )

    def _feedback_callback(self, message):
        if len(message.name) != len(message.position):
            self._set_error(
                'Malformed joint feedback: names/positions differ.'
            )
            return
        positions = dict(zip(message.name, message.position))
        if not all(name in positions for name in JOINT_NAMES):
            self._set_error('Joint feedback does not contain joint1..joint6.')
            return
        candidate = {name: float(positions[name]) for name in JOINT_NAMES}
        if not finite_joint_positions(candidate):
            self._set_error('Joint feedback contains a non-finite value.')
            return
        self.feedback_positions = candidate
        self.feedback_gripper = float(positions.get('gripper', 0.0))
        self.feedback_received_at = time.monotonic()

    def _arm_status_callback(self, message):
        self.arm_status = message
        self.arm_status_received_at = time.monotonic()

    def _feedback_is_fresh(self, now=None):
        if now is None:
            now = time.monotonic()
        return (
            self.feedback_received_at is not None
            and now - self.feedback_received_at <= self.feedback_timeout
        )

    def _arm_status_is_fresh(self, now=None):
        if now is None:
            now = time.monotonic()
        return (
            self.arm_status_received_at is not None
            and now - self.arm_status_received_at <= self.feedback_timeout
        )

    def _arm_status_is_normal(self):
        if self.arm_status is None:
            return False
        status_flags = [
            self.arm_status.joint_1_angle_limit,
            self.arm_status.joint_2_angle_limit,
            self.arm_status.joint_3_angle_limit,
            self.arm_status.joint_4_angle_limit,
            self.arm_status.joint_5_angle_limit,
            self.arm_status.joint_6_angle_limit,
            self.arm_status.communication_status_joint_1,
            self.arm_status.communication_status_joint_2,
            self.arm_status.communication_status_joint_3,
            self.arm_status.communication_status_joint_4,
            self.arm_status.communication_status_joint_5,
            self.arm_status.communication_status_joint_6,
        ]
        return (
            self.arm_status.ctrl_mode == 1
            and self.arm_status.arm_status == 0
            and self.arm_status.err_code == 0
            and not any(status_flags)
        )

    def _prepare_callback(self, request, response):
        del request
        success, message = self._start_preparing(time.monotonic())
        response.success = success
        response.message = message
        return response

    def _start_preparing(self, now, from_isolation=False):
        """Validate command ownership and begin the slow parking move."""
        if (
            self.state == DisableState.ISOLATING
            and not from_isolation
        ) or self.state in (
            DisableState.PREPARING,
            DisableState.READY,
            DisableState.DISABLING,
        ):
            return False, f'Sequence already {self.state.value}.'
        if not self._feedback_is_fresh(now):
            return False, (
                'No fresh joint feedback; arm was not commanded.'
            )
        if not self._arm_status_is_fresh(now):
            return False, 'No fresh arm status; arm was not commanded.'
        if not self._arm_status_is_normal():
            return False, 'Arm status is not normal CAN mode.'
        if self.count_publishers(self.command_topic) > 1:
            return False, (
                'Another joint command publisher is active; stop it first.'
            )
        if self.require_safe_start and not in_safe_envelope(
            self.feedback_positions,
            self.safe_envelope_feedback_tolerance,
        ):
            return False, (
                'Current J2/J3/J5 are outside the low-risk entry envelope; '
                'this node will not fold an arbitrary pose.'
            )

        self.target_positions = dict(self.feedback_positions)
        self.target_positions['joint2'] = self.park_joint2
        self.target_positions['joint3'] = self.park_joint3
        self.target_positions['joint5'] = self.park_joint5
        if not valid_joint_target(self.target_positions):
            return False, 'Calculated parking target is invalid.'
        self.target_gripper = self.feedback_gripper / self.gripper_val_mutiple
        self.prepare_started_at = now
        self.stable_since = None
        self._set_state(
            DisableState.PREPARING,
            'Moving slowly to parking target; keep clear and guard E-stop.',
        )
        return True, (
            'Preparation started. Wait until /piper_safe_disable_node/status '
            'reports READY.'
        )

    def _confirm_callback(self, request, response):
        if not request.data:
            response.success = False
            response.message = (
                'Confirmation must be true and authorizes physical disable.'
            )
            return response
        success, message = self._start_disabling(
            time.monotonic(),
            'Disable request sent after explicit operator confirmation.',
        )
        response.success = success
        response.message = message
        return response

    def _start_disabling(self, now, detail):
        """Validate the parked state and send the driver disable request."""
        if self.state != DisableState.READY:
            return False, f'Not ready; current state is {self.state.value}.'
        if (
            not self._feedback_is_fresh(now)
            or not self._arm_status_is_fresh(now)
        ):
            return False, (
                'Feedback/status became stale; arm stays enabled.'
            )
        if not self._arm_status_is_normal():
            return False, 'Arm status is abnormal; arm stays enabled.'
        if self._target_error() > self.ready_drift_tolerance:
            return False, (
                'Arm drifted from parking target; arm stays enabled.'
            )
        if not self.enable_client.service_is_ready():
            return False, (
                'Enable service is unavailable; arm stays enabled.'
            )

        disable_request = Enable.Request()
        disable_request.enable_request = False
        self.disable_future = self.enable_client.call_async(disable_request)
        self.disable_started_at = now
        self._set_state(
            DisableState.DISABLING,
            detail,
        )
        return True, 'Disable request accepted; remain clear of the arm.'

    def _cancel_callback(self, request, response):
        del request
        if self.state in (DisableState.ISOLATING, DisableState.DISABLING):
            response.success = False
            response.message = 'A safety-critical service request is in flight.'
            return response
        if self.state == DisableState.DISABLED:
            response.success = False
            response.message = 'Arm is already disabled.'
            return response
        self.target_positions = None
        self.stable_since = None
        self._set_state(
            DisableState.IDLE,
            'Sequence cancelled; no disable command was sent.',
        )
        response.success = True
        response.message = 'Cancelled; arm remains enabled.'
        return response

    def _timer_callback(self):
        now = time.monotonic()
        if self.state == DisableState.IDLE and self.auto_start:
            self._update_auto_start(now)
        elif self.state == DisableState.ISOLATING:
            self._update_isolating(now)
        elif self.state == DisableState.PREPARING:
            self._update_preparing(now)
        elif self.state == DisableState.READY:
            self._update_ready(now)
        elif self.state == DisableState.DISABLING:
            self._update_disabling(now)

    def _update_auto_start(self, now):
        elapsed = now - self.auto_sequence_started_at
        if elapsed > self.startup_timeout:
            self._set_error(
                'Startup timed out waiting for feedback, status, bridge, or '
                'the enable service. No disable request was sent.'
            )
            return
        if elapsed < self.startup_discovery_delay:
            return
        if (
            not self._feedback_is_fresh(now)
            or not self._arm_status_is_fresh(now)
            or not self.enable_client.service_is_ready()
        ):
            return
        if (
            self.auto_isolate_bridge
            and self.bridge_lock_client.service_is_ready()
        ):
            request = SetBool.Request()
            request.data = False
            self.bridge_lock_future = self.bridge_lock_client.call_async(
                request
            )
            self.isolation_started_at = now
            self.isolation_phase = 'LOCKING'
            self._set_state(
                DisableState.ISOLATING,
                'Locking the trajectory bridge before taking command output.',
            )
            return
        if self.count_publishers(self.command_topic) <= 1:
            success, message = self._start_preparing(now)
            if not success:
                self._set_error(message)

    def _update_isolating(self, now):
        if now - self.isolation_started_at > self.startup_timeout:
            self._set_error(
                'Bridge isolation timed out; no parking or disable command '
                'was sent.'
            )
            return
        if self.isolation_phase == 'LOCKING':
            if not self.bridge_lock_future.done():
                return
            try:
                result = self.bridge_lock_future.result()
            except Exception as exc:  # noqa: B902
                self._set_error(f'Bridge lock service failed: {exc}')
                return
            if not result.success:
                self._set_error(f'Bridge lock rejected: {result.message}')
                return
            self.isolation_phase = 'WAIT_YIELD'
        if self.isolation_phase == 'WAIT_YIELD':
            if not self.bridge_yield_client.service_is_ready():
                return
            self.bridge_yield_future = self.bridge_yield_client.call_async(
                Trigger.Request()
            )
            self.isolation_phase = 'YIELDING'
            return
        if self.isolation_phase == 'YIELDING':
            if not self.bridge_yield_future.done():
                return
            try:
                result = self.bridge_yield_future.result()
            except Exception as exc:  # noqa: B902
                self._set_error(f'Bridge yield service failed: {exc}')
                return
            if not result.success:
                self._set_error(f'Bridge yield rejected: {result.message}')
                return
            self.isolation_phase = 'WAIT_PUBLISHER'
        if self.isolation_phase == 'WAIT_PUBLISHER':
            if self.count_publishers(self.command_topic) > 1:
                return
            success, message = self._start_preparing(
                now, from_isolation=True
            )
            if not success:
                self._set_error(message)

    def _update_preparing(self, now):
        if not self._feedback_is_fresh(now):
            self._set_error(
                'Joint feedback timed out; command publishing stopped.'
            )
            return
        if (
            not self._arm_status_is_fresh(now)
            or not self._arm_status_is_normal()
        ):
            self._set_error('Arm status became stale or abnormal.')
            return
        if self.count_publishers(self.command_topic) > 1:
            self._set_error('Another joint command publisher appeared.')
            return
        if now - self.prepare_started_at > self.prepare_timeout:
            self._set_error('Parking target was not reached before timeout.')
            return

        self._publish_target()
        if self._target_error() <= self.position_tolerance:
            if self.stable_since is None:
                self.stable_since = now
            elif now - self.stable_since >= self.stable_duration:
                self._set_state(
                    DisableState.READY,
                    'Parking pose is stable; arm is still enabled.',
                )
        else:
            self.stable_since = None

    def _update_ready(self, now):
        if not self._feedback_is_fresh(now):
            self._set_error(
                'Joint feedback timed out while waiting for confirm.'
            )
            return
        if (
            not self._arm_status_is_fresh(now)
            or not self._arm_status_is_normal()
        ):
            self._set_error('Arm status became stale or abnormal while READY.')
            return
        if self._target_error() > self.ready_drift_tolerance:
            self._set_error('Arm drifted away from the parking pose.')
            return
        if self.auto_disable_when_ready:
            success, message = self._start_disabling(
                now,
                'Automatic one-command sequence reached a stable parking '
                'pose; disable request sent.',
            )
            if not success:
                self._set_error(message)

    def _update_disabling(self, now):
        if self.disable_future is None:
            self._set_error('Internal error: missing disable future.')
            return
        if self.disable_future.done():
            try:
                result = self.disable_future.result()
            except Exception as exc:  # noqa: B902
                self._set_error(f'Disable service failed: {exc}')
                return
            if result.enable_response:
                self._set_state(
                    DisableState.DISABLED,
                    'Driver reports disable succeeded. Motors are disabled; '
                    'gravity settling remains possible.',
                )
            else:
                self._set_error(
                    'Driver did not confirm disable; treat arm as enabled.'
                )
            return
        if now - self.disable_started_at > self.disable_timeout:
            self._set_error(
                'Disable service timed out; treat arm as enabled and keep '
                'clear.'
            )

    def _publish_target(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = JOINT_NAMES + ['joint7']
        message.position = [
            self.target_positions[name] for name in JOINT_NAMES
        ] + [self.target_gripper]
        message.velocity = [0.0] * 6 + [self.speed_percent]
        message.effort = [0.0] * 6 + [self.gripper_effort]
        self.command_publisher.publish(message)

    def _target_error(self):
        if self.feedback_positions is None or self.target_positions is None:
            return math.inf
        return max(
            abs(self.feedback_positions[name] - self.target_positions[name])
            for name in JOINT_NAMES
        )

    def _set_error(self, detail):
        if self.state in (DisableState.DISABLED, DisableState.ERROR):
            return
        self._set_state(DisableState.ERROR, detail)
        self.get_logger().error(detail)

    def _set_state(self, state, detail):
        self.state = state
        self.detail = detail
        self._publish_state()
        self.get_logger().info(f'{state.value}: {detail}')

    def _publish_state(self):
        status = String()
        status.data = f'{self.state.value}: {self.detail}'
        self.status_publisher.publish(status)
        ready = Bool()
        ready.data = self.state == DisableState.READY
        self.ready_publisher.publish(ready)


def main(args=None):
    """Run the safe disable node."""
    rclpy.init(args=args)
    node = SafeDisableNode()
    try:
        if node.auto_start and node.exit_when_finished:
            terminal_states = (DisableState.DISABLED, DisableState.ERROR)
            while rclpy.ok() and node.state not in terminal_states:
                rclpy.spin_once(node, timeout_sec=0.1)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warning(
            'Node stopped. No automatic disable command was sent.'
        )
    finally:
        succeeded = node.state == DisableState.DISABLED
        one_shot = node.auto_start and node.exit_when_finished
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if one_shot and not succeeded:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
