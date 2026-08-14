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
    allow_latched_target=False,
):
    """Return (ready, reason) for one physical execution request."""
    if not perception:
        return False, 'waiting_for_perception_status'
    if not perception.get('marker_to_handle_configured', False):
        return False, 'marker_to_handle_not_configured'
    if perception.get('target_semantics') != 'handle_apex':
        return False, 'unexpected_target_semantics'
    if str(perception.get('target_frame', '')).lstrip('/') != str(
        expected_frame
    ).lstrip('/'):
        return False, 'unexpected_perception_frame'
    # During active observation the completed search pose publishes a
    # stability-checked, transient-local target latch. The live
    # perception-valid bit may expire while the downstream one-shot request
    # is prepared, so the caller may authorize that observer latch instead.
    if not allow_latched_target and not perception.get('valid', False):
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


def observation_target_latched(observation):
    """Return true only for the active observer's completed target latch."""
    return (
        observation.get('interface_version')
        == 'piper_active_observation/v3'
        and observation.get('state') == 'FOUND'
        and observation.get('stable_target_seen', False)
        and not observation.get('active', False)
    )


def startup_safe_park_reason(status, required):
    """Return whether guarded startup homing permits target search."""
    if not required:
        return True, 'startup_safe_park_not_required'
    if not status:
        return False, 'waiting_for_startup_safe_park_status'
    if status.get('interface_version') != 'piper_startup_safe_park/v1':
        return False, 'unexpected_startup_safe_park_interface'
    state = str(status.get('state', ''))
    if state == 'ERROR':
        detail = str(status.get('detail', 'unknown_error'))
        return False, f'startup_safe_park_error:{detail}'
    if state != 'READY':
        return False, f'startup_safe_park_{state.lower() or "waiting"}'
    if not status.get('bridge_armed', False):
        return False, 'startup_safe_park_bridge_not_armed'
    if not status.get('at_safe_park', False):
        return False, 'startup_safe_park_not_verified'
    return True, 'startup_safe_park_ready'


def observation_start_reason(
    perception,
    bridge,
    motion_in_progress,
    minimum_missing_age,
):
    """Return whether a safe state may seek and latch a marker target."""
    if motion_in_progress:
        return False, 'pick_motion_in_progress'
    if not perception:
        return False, 'waiting_for_perception_status'
    if not perception.get('marker_to_handle_configured', False):
        return False, 'marker_to_handle_not_configured'
    state = str(perception.get('state', ''))
    input_age = perception.get('input_age_seconds')
    missing = state == 'waiting_for_marker' or input_age is None
    if isinstance(input_age, (int, float)) and math.isfinite(input_age):
        missing = input_age >= minimum_missing_age
    marker_visible = perception.get('valid', False) or not missing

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
        return False, 'gripper_hold_active'
    if marker_visible:
        return True, 'marker_visible_requires_observation_latch'
    return True, 'marker_missing_and_bridge_safe'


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
            'pick_result_topic',
            '/takeaway_pick_task/result',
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
        self.declare_parameter('active_observation_enabled', False)
        self.declare_parameter(
            'observation_status_topic',
            '/piper_active_observation/status',
        )
        self.declare_parameter(
            'observation_start_service',
            '/piper_active_observation/start',
        )
        self.declare_parameter(
            'observation_marker_missing_seconds', 1.0
        )
        self.declare_parameter('startup_safe_park_required', False)
        self.declare_parameter(
            'startup_safe_park_status_topic',
            '/piper_startup_safe_park/status',
        )

        self.expected_frame = self._string('expected_frame').lstrip('/')
        self.status_timeout = self._positive('status_timeout_seconds')
        self.ready_sample_count = self._positive_integer(
            'ready_sample_count'
        )
        observation_enabled = self.get_parameter(
            'active_observation_enabled'
        ).value
        if not isinstance(observation_enabled, bool):
            raise ValueError('active_observation_enabled must be boolean')
        self.active_observation_enabled = observation_enabled
        startup_required = self.get_parameter(
            'startup_safe_park_required'
        ).value
        if not isinstance(startup_required, bool):
            raise ValueError('startup_safe_park_required must be boolean')
        self.startup_safe_park_required = startup_required
        self.observation_marker_missing_seconds = self._positive(
            'observation_marker_missing_seconds'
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
        self.create_subscription(
            String,
            self._string('observation_status_topic'),
            self._on_observation,
            latched,
        )
        self.create_subscription(
            String,
            self._string('startup_safe_park_status_topic'),
            self._on_startup_safe_park,
            latched,
        )
        self.create_subscription(
            String,
            self._string('pick_result_topic'),
            self._on_pick_result,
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
        self.observation_start_client = self.create_client(
            Trigger,
            self._string('observation_start_service'),
        )
        self.create_service(Trigger, '~/execute', self._on_execute)
        self.create_service(Trigger, '~/clear', self._on_clear)
        self.create_timer(0.1, self._tick)

        self.perception = {}
        self.pick_input = {}
        self.bridge = {}
        self.observation = {}
        self.startup_safe_park = {}
        self.received_at = {
            'perception': None,
            'pick_input': None,
            'bridge': None,
            'observation': None,
            'startup_safe_park': None,
        }
        self.consecutive_ready = 0
        self.prepare_future = None
        self.clear_future = None
        self.observation_start_future = None
        self.observation_attempted = False
        self.observation_requested = False
        self.execution_requested = False
        self.task_succeeded = False
        self.pick_result = {}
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

    def _on_observation(self, message):
        self.observation = parse_status(message.data)
        self.received_at['observation'] = time.monotonic()

    def _on_startup_safe_park(self, message):
        self.startup_safe_park = parse_status(message.data)
        self.received_at['startup_safe_park'] = time.monotonic()

    def _on_pick_result(self, message):
        result = parse_status(message.data)
        if result.get('interface_version') != 'piper_pick_task_result/v1':
            return
        self.pick_result = result
        if result.get('state') == 'SUCCEEDED':
            self.task_succeeded = True
            # This process coordinates exactly one physical pick.  Do not
            # reset the observation latch here: doing so let the next timer
            # tick start another scan immediately after safe_park.
            self.observation_attempted = True
            self.observation_requested = False
            self.last_state = 'POST_PICK_WAITING'
            self.last_detail = 'pick_succeeded_at_safe_park'
        elif result.get('state') == 'FAILED':
            self.task_succeeded = False
            self.last_state = 'TASK_FAILED'
            self.last_detail = 'pick_task_failed; observation_not_started'

    def _fresh(self, name, now):
        return status_age(now, self.received_at[name]) <= self.status_timeout

    def _ready(self, now):
        # Perception and pick-input are continuous data streams.  The
        # trajectory bridge status is intentionally transient-local and
        # event-driven: it publishes on every lock/arm/fault transition, not
        # as a heartbeat.  Its embedded feedback_fresh and arm_status_normal
        # fields are checked by readiness_reason below.
        startup_ready, startup_reason = startup_safe_park_reason(
            self.startup_safe_park,
            self.startup_safe_park_required,
        )
        if not startup_ready:
            return False, startup_reason
        for name in ('perception', 'pick_input'):
            if not self._fresh(name, now):
                return False, f'{name}_status_stale'
        if self.observation_start_future is not None:
            return False, 'active_observation_starting'
        if self.observation.get('active', False):
            return False, 'active_observation_in_progress'
        observation_latched = observation_target_latched(self.observation)
        if self.active_observation_enabled and not observation_latched:
            return False, 'active_observation_target_not_latched'
        return readiness_reason(
            self.perception,
            self.pick_input,
            self.bridge,
            self.expected_frame,
            allow_latched_target=observation_latched,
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
        if (
            self.observation_start_future is not None
            or self.observation.get('active', False)
        ):
            response.success = False
            response.message = 'Cannot clear while active observation runs.'
            return response
        if not self.clear_client.service_is_ready():
            response.success = False
            response.message = 'Target clear service is unavailable.'
            return response
        self.clear_future = self.clear_client.call_async(Trigger.Request())
        self.execution_requested = False
        self.task_succeeded = False
        self.pick_result = {}
        self.observation_attempted = False
        self.observation_requested = False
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

        if (
            self.observation_start_future is not None
            and self.observation_start_future.done()
        ):
            future = self.observation_start_future
            self.observation_start_future = None
            try:
                result = future.result()
            except Exception as error:  # noqa: BLE001
                self.observation_requested = False
                self.last_state = 'OBSERVATION_FAILED'
                self.last_detail = f'observation_service_error: {error}'
            else:
                self.observation_requested = bool(result.success)
                if result.success:
                    self.last_state = 'OBSERVING'
                    self.last_detail = result.message
                else:
                    self.last_state = 'OBSERVATION_FAILED'
                    self.last_detail = result.message

    def _maybe_start_observation(self):
        if (
            not self.active_observation_enabled
            or self.task_succeeded
            or self.observation_attempted
            or self.observation_start_future is not None
        ):
            return
        startup_ready, _reason = startup_safe_park_reason(
            self.startup_safe_park,
            self.startup_safe_park_required,
        )
        if not startup_ready:
            return
        allowed, _reason = observation_start_reason(
            self.perception,
            self.bridge,
            self.execution_requested and not self.task_succeeded,
            self.observation_marker_missing_seconds,
        )
        if not allowed or not self.observation_start_client.service_is_ready():
            return
        self.observation_attempted = True
        self.observation_start_future = (
            self.observation_start_client.call_async(Trigger.Request())
        )
        self.last_state = 'STARTING_OBSERVATION'
        self.last_detail = 'marker_missing; requesting guarded scan'

    def _tick(self):
        self._complete_futures()
        self._maybe_start_observation()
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
            (not self.execution_requested or self.task_succeeded)
            and self.prepare_future is None
            and self.clear_future is None
        ):
            observation_state = self.observation.get('state')
            observation_active = bool(self.observation.get('active', False))
            if self.observation_start_future is not None:
                self.last_state = 'STARTING_OBSERVATION'
                self.last_detail = 'waiting_for_observation_start_service'
            elif observation_active:
                self.last_state = 'OBSERVING'
                self.last_detail = str(observation_state)
            elif (
                self.observation_attempted
                and observation_state in {
                    'REJECTED_START_STATE',
                    'ERROR_COLLISION_MODEL',
                    'ERROR_PERCEPTION_RESET',
                    'ERROR_TARGET',
                    'ERROR_PLANNING',
                    'ERROR_EXECUTION',
                    'EXHAUSTED',
                    'STOPPED',
                }
                and not ready
            ):
                self.last_state = 'OBSERVATION_FAILED'
                self.last_detail = str(
                    self.observation.get('detail', observation_state)
                )
            elif (
                self.task_succeeded
                and observation_state == 'FOUND'
                and self.perception.get('valid', False)
            ):
                self.last_state = 'POST_PICK_TARGET_FOUND'
                self.last_detail = (
                    'active_observation_reacquired_stable_target; restart '
                    'the one-shot task before the next pick'
                )
            elif (
                self.task_succeeded
                and self.perception.get('valid', False)
            ):
                self.last_state = 'POST_PICK_TARGET_VISIBLE'
                self.last_detail = 'target_remained_visible_at_safe_park'
            elif ready and self.consecutive_ready >= self.ready_sample_count:
                if self.task_succeeded:
                    self.last_state = 'POST_PICK_TARGET_FOUND'
                    self.last_detail = (
                        'target_reacquired; restart the one-shot task before '
                        'the next pick'
                    )
                else:
                    self.last_state = 'READY'
                    self.last_detail = (
                        'call ~/execute to start the MoveIt task'
                    )
            else:
                self.last_state = (
                    'POST_PICK_WAITING'
                    if self.task_succeeded
                    else 'WAITING'
                )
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
            'pick_task_state': self.pick_result.get('state'),
            'post_pick_observation': self.task_succeeded,
            'perception_state': self.perception.get('state'),
            'handle_xyz': handle_xyz,
            'prepared_xyz': self.pick_input.get('prepared_xyz'),
            'bridge_state': self.bridge.get('state'),
            'startup_safe_park_required': (
                self.startup_safe_park_required
            ),
            'startup_safe_park_state': self.startup_safe_park.get(
                'state'
            ),
            'startup_safe_park_ready': startup_safe_park_reason(
                self.startup_safe_park,
                self.startup_safe_park_required,
            )[0],
            'active_observation_enabled': (
                self.active_observation_enabled
            ),
            'observation_state': self.observation.get('state'),
            'observation_waypoint': self.observation.get(
                'waypoint_index'
            ),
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
