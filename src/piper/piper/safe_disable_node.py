#!/usr/bin/env python3
"""Two-stage, operator-confirmed safe disable node for a PiPER arm."""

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


class DisableState(Enum):
    """Internal state of the two-stage disable sequence."""

    IDLE = 'IDLE'
    PREPARING = 'PREPARING'
    READY = 'READY'
    DISABLING = 'DISABLING'
    DISABLED = 'DISABLED'
    ERROR = 'ERROR'


def in_safe_envelope(positions):
    """Return whether J2/J3/J5 are inside the documented low-risk range."""
    return (
        0.0 <= positions['joint2'] < 0.1745
        and -0.1745 < positions['joint3'] <= 0.0
        and 0.2094 < positions['joint5'] < 0.7854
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


class SafeDisableNode(Node):
    """Prepare a folded pose, then disable only after support confirmation."""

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

        self.timer = self.create_timer(
            1.0 / self.publish_rate, self._timer_callback
        )
        self._publish_state()
        self.get_logger().warning(
            'Safe disable is two-stage. Reaching READY does not disable the '
            'arm. External padded support must be installed before confirm.'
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
        now = time.monotonic()
        if self.state in (
            DisableState.PREPARING,
            DisableState.READY,
            DisableState.DISABLING,
        ):
            response.success = False
            response.message = f'Sequence already {self.state.value}.'
            return response
        if not self._feedback_is_fresh(now):
            response.success = False
            response.message = (
                'No fresh joint feedback; arm was not commanded.'
            )
            return response
        if not self._arm_status_is_fresh(now):
            response.success = False
            response.message = 'No fresh arm status; arm was not commanded.'
            return response
        if not self._arm_status_is_normal():
            response.success = False
            response.message = 'Arm status is not normal CAN mode.'
            return response
        if self.count_publishers(self.command_topic) > 1:
            response.success = False
            response.message = (
                'Another joint command publisher is active; stop it first.'
            )
            return response
        if self.require_safe_start and not in_safe_envelope(
            self.feedback_positions
        ):
            response.success = False
            response.message = (
                'Current J2/J3/J5 are outside the low-risk entry envelope; '
                'this node will not fold an arbitrary pose.'
            )
            return response

        self.target_positions = dict(self.feedback_positions)
        self.target_positions['joint2'] = self.park_joint2
        self.target_positions['joint3'] = self.park_joint3
        self.target_positions['joint5'] = self.park_joint5
        if not valid_joint_target(self.target_positions):
            response.success = False
            response.message = 'Calculated parking target is invalid.'
            return response
        self.target_gripper = self.feedback_gripper / self.gripper_val_mutiple
        self.prepare_started_at = now
        self.stable_since = None
        self._set_state(
            DisableState.PREPARING,
            'Moving slowly to parking target; keep clear and guard E-stop.',
        )
        response.success = True
        response.message = (
            'Preparation started. Wait until /piper_safe_disable_node/status '
            'reports READY.'
        )
        return response

    def _confirm_callback(self, request, response):
        if not request.data:
            response.success = False
            response.message = (
                'Confirmation must be true and means padded support is fitted.'
            )
            return response
        now = time.monotonic()
        if self.state != DisableState.READY:
            response.success = False
            response.message = (
                f'Not ready; current state is {self.state.value}.'
            )
            return response
        if (
            not self._feedback_is_fresh(now)
            or not self._arm_status_is_fresh(now)
        ):
            response.success = False
            response.message = (
                'Feedback/status became stale; arm stays enabled.'
            )
            return response
        if not self._arm_status_is_normal():
            response.success = False
            response.message = 'Arm status is abnormal; arm stays enabled.'
            return response
        if self._target_error() > self.ready_drift_tolerance:
            response.success = False
            response.message = (
                'Arm drifted from parking target; arm stays enabled.'
            )
            return response
        if not self.enable_client.service_is_ready():
            response.success = False
            response.message = (
                'Enable service is unavailable; arm stays enabled.'
            )
            return response

        disable_request = Enable.Request()
        disable_request.enable_request = False
        self.disable_future = self.enable_client.call_async(disable_request)
        self.disable_started_at = now
        self._set_state(
            DisableState.DISABLING,
            'Disable request sent after operator support confirmation.',
        )
        response.success = True
        response.message = 'Disable request accepted; remain clear of the arm.'
        return response

    def _cancel_callback(self, request, response):
        del request
        if self.state == DisableState.DISABLING:
            response.success = False
            response.message = 'Disable request is already in flight.'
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
        if self.state == DisableState.PREPARING:
            self._update_preparing(now)
        elif self.state == DisableState.READY:
            self._update_ready(now)
        elif self.state == DisableState.DISABLING:
            self._update_disabling(now)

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
                    'Parking pose stable. Arm is STILL ENABLED. Fit padded '
                    'external support, then call confirm with data=true.',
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
                    'Driver reports disable succeeded. Keep support in place.',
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
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warning(
            'Node stopped. No automatic disable command was sent.'
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
