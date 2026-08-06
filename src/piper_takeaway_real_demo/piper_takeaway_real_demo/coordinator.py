#!/usr/bin/env python3
"""Coordinate one supervised perception snapshot with the MoveIt task."""

from __future__ import annotations

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def parse_status(message):
    """Return a JSON object, or an empty mapping for malformed input."""
    try:
        value = json.loads(message)
    except (TypeError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def status_age(now, received_at):
    """Return elapsed monotonic seconds for a received status."""
    if received_at is None:
        return math.inf
    return max(0.0, float(now) - float(received_at))


def readiness_reason(
    perception,
    pick_input,
    bridge,
    expected_frame,
):
    """Return (ready, reason) for one physical execution request."""
    if not perception:
        return False, 'waiting_for_perception_status'
    if not perception.get('marker_to_handle_configured', False):
        return False, 'marker_to_handle_not_configured'
    if perception.get('target_semantics') != 'handle_center':
        return False, 'unexpected_target_semantics'
    if str(perception.get('target_frame', '')).lstrip('/') != str(
        expected_frame
    ).lstrip('/'):
        return False, 'unexpected_perception_frame'
    if not perception.get('valid', False):
        return False, 'perception_not_stable'

    if not pick_input:
        return False, 'waiting_for_pick_input_status'
    if str(pick_input.get('expected_frame', '')).lstrip('/') != str(
        expected_frame
    ).lstrip('/'):
        return False, 'unexpected_pick_input_frame'
    if pick_input.get('state') != 'perception_ready':
        return False, 'pick_input_not_ready'
    if not pick_input.get('fresh', False):
        return False, 'pick_input_pose_stale'

    if not bridge:
        return False, 'waiting_for_bridge_status'
    if not bridge.get('execution_enabled', False):
        return False, 'trajectory_bridge_locked'
    if not bridge.get('feedback_fresh', False):
        return False, 'physical_feedback_stale'
    if not bridge.get('arm_status_normal', False):
        return False, 'arm_status_abnormal'
    if bridge.get('active_group') is not None:
        return False, 'trajectory_already_active'
    if bridge.get('gripper_hold_enabled', False):
        return False, 'previous_gripper_hold_active'
    return True, 'ready'


class TakeawayDemoCoordinator(Node):
    """Expose READY status and one explicit execute service."""

    def __init__(self):
        super().__init__('piper_takeaway_real_demo')
        self.declare_parameter(
            'perception_status_topic',
            '/takeaway_perception/handle_status',
        )
        self.declare_parameter(
            'pick_input_status_topic',
            '/takeaway_pick_input/status',
        )
        self.declare_parameter(
            'bridge_status_topic',
            '/piper_real_trajectory_bridge/status',
        )
        self.declare_parameter(
            'prepare_service',
            '/takeaway_pick_input/prepare',
        )
        self.declare_parameter(
            'clear_service',
            '/takeaway_pick_input/clear',
        )
        self.declare_parameter(
            'status_topic',
            '/piper_takeaway_real_demo/status',
        )
        self.declare_parameter('expected_frame', 'base_link')
        self.declare_parameter('status_timeout_seconds', 1.0)
        self.declare_parameter('ready_sample_count', 5)

        self.expected_frame = self._string('expected_frame').lstrip('/')
        self.status_timeout = self._positive('status_timeout_seconds')
        self.ready_sample_count = self._positive_integer(
            'ready_sample_count'
        )

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_publisher = self.create_publisher(
            String,
            self._string('status_topic'),
            latched,
        )
        self.create_subscription(
            String,
            self._string('perception_status_topic'),
            self._on_perception,
            latched,
        )
        self.create_subscription(
            String,
            self._string('pick_input_status_topic'),
            self._on_pick_input,
            latched,
        )
        self.create_subscription(
            String,
            self._string('bridge_status_topic'),
            self._on_bridge,
            latched,
        )

        self.prepare_client = self.create_client(
            Trigger,
            self._string('prepare_service'),
        )
        self.clear_client = self.create_client(
            Trigger,
            self._string('clear_service'),
        )
        self.create_service(Trigger, '~/execute', self._on_execute)
        self.create_service(Trigger, '~/clear', self._on_clear)
        self.create_timer(0.1, self._tick)

        self.perception = {}
        self.pick_input = {}
        self.bridge = {}
        self.received_at = {
            'perception': None,
            'pick_input': None,
            'bridge': None,
        }
        self.consecutive_ready = 0
        self.prepare_future = None
        self.clear_future = None
        self.execution_requested = False
        self.last_state = 'WAITING'
        self.last_detail = 'waiting_for_status'
        self.last_log = None

    def _string(self, name):
        value = self.get_parameter(name).value
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{name} must be a non-empty string')
        return value.strip()

    def _positive(self, name):
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be finite and positive')
        return value

    def _positive_integer(self, name):
        value = self.get_parameter(name).value
        if isinstance(value, bool) or int(value) != value or int(value) < 1:
            raise ValueError(f'{name} must be a positive integer')
        return int(value)

    def _on_perception(self, message):
        self.perception = parse_status(message.data)
        self.received_at['perception'] = time.monotonic()

    def _on_pick_input(self, message):
        self.pick_input = parse_status(message.data)
        self.received_at['pick_input'] = time.monotonic()

    def _on_bridge(self, message):
        self.bridge = parse_status(message.data)
        self.received_at['bridge'] = time.monotonic()

    def _fresh(self, name, now):
        return status_age(now, self.received_at[name]) <= self.status_timeout

    def _ready(self, now):
        # Perception and pick-input are continuous data streams.  The
        # trajectory bridge status is intentionally transient-local and
        # event-driven: it publishes on every lock/arm/fault transition, not
        # as a heartbeat.  Its embedded feedback_fresh and arm_status_normal
        # fields are checked by readiness_reason below.
        for name in ('perception', 'pick_input'):
            if not self._fresh(name, now):
                return False, f'{name}_status_stale'
        return readiness_reason(
            self.perception,
            self.pick_input,
            self.bridge,
            self.expected_frame,
        )

    def _on_execute(self, _request, response):
        ready, reason = self._ready(time.monotonic())
        if self.prepare_future is not None:
            response.success = False
            response.message = 'A target preparation request is in progress.'
            return response
        if self.execution_requested:
            response.success = False
            response.message = 'This demo already accepted one execution.'
            return response
        if not ready or self.consecutive_ready < self.ready_sample_count:
            response.success = False
            response.message = (
                f'Demo is not READY: {reason}; stable cycles='
                f'{self.consecutive_ready}/{self.ready_sample_count}.'
            )
            return response
        if not self.prepare_client.service_is_ready():
            response.success = False
            response.message = 'Target preparation service is unavailable.'
            return response

        self.prepare_future = self.prepare_client.call_async(
            Trigger.Request()
        )
        self.last_state = 'PREPARING_TARGET'
        self.last_detail = 'downstream_prepare_requested'
        response.success = True
        response.message = (
            'Execution request accepted. Preparing one stable handle target; '
            'the waiting MoveIt task will consume it.'
        )
        self.get_logger().warning(response.message)
        return response

    def _on_clear(self, _request, response):
        if self.prepare_future is not None:
            response.success = False
            response.message = 'Cannot clear while target preparation runs.'
            return response
        if not self.clear_client.service_is_ready():
            response.success = False
            response.message = 'Target clear service is unavailable.'
            return response
        self.clear_future = self.clear_client.call_async(Trigger.Request())
        self.execution_requested = False
        self.last_state = 'CLEARING'
        self.last_detail = 'downstream_clear_requested'
        response.success = True
        response.message = 'Clear request accepted.'
        return response

    def _complete_futures(self):
        if self.prepare_future is not None and self.prepare_future.done():
            future = self.prepare_future
            self.prepare_future = None
            try:
                result = future.result()
            except Exception as error:  # noqa: BLE001
                self.last_state = 'ERROR'
                self.last_detail = f'prepare_service_error: {error}'
            else:
                if result.success:
                    self.execution_requested = True
                    self.last_state = 'TARGET_SENT'
                    self.last_detail = result.message
                else:
                    self.last_state = 'ERROR'
                    self.last_detail = result.message

        if self.clear_future is not None and self.clear_future.done():
            future = self.clear_future
            self.clear_future = None
            try:
                result = future.result()
            except Exception as error:  # noqa: BLE001
                self.last_state = 'ERROR'
                self.last_detail = f'clear_service_error: {error}'
            else:
                self.last_state = 'WAITING' if result.success else 'ERROR'
                self.last_detail = result.message

    def _tick(self):
        self._complete_futures()
        now = time.monotonic()
        ready, reason = self._ready(now)
        if ready:
            self.consecutive_ready = min(
                self.ready_sample_count,
                self.consecutive_ready + 1,
            )
        else:
            self.consecutive_ready = 0

        if (
            not self.execution_requested
            and self.prepare_future is None
            and self.clear_future is None
        ):
            if ready and self.consecutive_ready >= self.ready_sample_count:
                self.last_state = 'READY'
                self.last_detail = 'call ~/execute to start the MoveIt task'
            else:
                self.last_state = 'WAITING'
                self.last_detail = reason

        handle_values = self.perception.get(
            'handle_base_xyz_qxyzw',
            [],
        )
        handle_xyz = (
            handle_values[:3]
            if isinstance(handle_values, list) and len(handle_values) >= 3
            else None
        )
        payload = {
            'interface_version': 'piper_takeaway_real_demo/v1',
            'state': self.last_state,
            'detail': self.last_detail,
            'ready': self.last_state == 'READY',
            'stable_cycles': self.consecutive_ready,
            'required_stable_cycles': self.ready_sample_count,
            'expected_frame': self.expected_frame,
            'execution_requested': self.execution_requested,
            'perception_state': self.perception.get('state'),
            'handle_xyz': handle_xyz,
            'prepared_xyz': self.pick_input.get('prepared_xyz'),
            'bridge_state': self.bridge.get('state'),
        }
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_publisher.publish(message)

        log_value = (self.last_state, self.last_detail)
        if log_value != self.last_log:
            self.last_log = log_value
            self.get_logger().info(
                f'DEMO {self.last_state}: {self.last_detail}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = TakeawayDemoCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
