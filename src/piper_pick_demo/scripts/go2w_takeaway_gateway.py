#!/usr/bin/env python3
"""Go2/Go2W agent-facing safety gateway for preparing a bag-pick target."""

import json
import math
import threading
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def twist_is_zero(message, linear_epsilon, angular_epsilon):
    """Return true when all commanded base velocities are near zero."""
    linear = (message.linear.x, message.linear.y, message.linear.z)
    angular = (message.angular.x, message.angular.y, message.angular.z)
    values_are_finite = all(
        math.isfinite(value) for value in linear + angular
    )
    linear_is_zero = max(abs(value) for value in linear) <= linear_epsilon
    angular_is_zero = max(abs(value) for value in angular) <= angular_epsilon
    return values_are_finite and linear_is_zero and angular_is_zero


def base_gate_state(
    now,
    last_command_time,
    zero_since,
    command_timeout,
    settle_seconds,
):
    """Return (ready, reason) for the command-level base stop gate."""
    if last_command_time is None:
        return False, 'No /cmd_vel command has been observed.'
    command_age = now - last_command_time
    if command_age > command_timeout:
        return False, (
            f'Base command is stale ({command_age:.3f}s); publish zero '
            'cmd_vel while preparing the manipulation handoff.'
        )
    if zero_since is None:
        return False, 'The latest base command is not zero.'
    settled_for = now - zero_since
    if settled_for < settle_seconds:
        return False, (
            f'Zero command has been stable for {settled_for:.3f}s; '
            f'{settle_seconds:.3f}s is required.'
        )
    return True, 'base_command_settled'


class Go2wTakeawayGateway(Node):
    """Expose stable standard ROS services to the Go2W agent launcher."""

    def __init__(self):
        super().__init__('go2w_takeaway')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter(
            'pick_prepare_service', '/takeaway_pick_input/prepare'
        )
        self.declare_parameter(
            'pick_clear_service', '/takeaway_pick_input/clear'
        )
        self.declare_parameter('status_topic', '/go2w_takeaway/status')
        self.declare_parameter('linear_zero_epsilon', 0.005)
        self.declare_parameter('angular_zero_epsilon', 0.01)
        self.declare_parameter('base_settle_seconds', 1.0)
        self.declare_parameter('cmd_vel_timeout_seconds', 0.50)
        self.declare_parameter('downstream_timeout_seconds', 2.0)

        self.cmd_vel_topic = self._string('cmd_vel_topic')
        self.pick_prepare_service = self._string('pick_prepare_service')
        self.pick_clear_service = self._string('pick_clear_service')
        self.status_topic = self._string('status_topic')
        self.linear_epsilon = self._positive('linear_zero_epsilon')
        self.angular_epsilon = self._positive('angular_zero_epsilon')
        self.settle_seconds = self._positive('base_settle_seconds')
        self.command_timeout = self._positive('cmd_vel_timeout_seconds')
        self.downstream_timeout = self._positive(
            'downstream_timeout_seconds'
        )

        self.callback_group = ReentrantCallbackGroup()
        self.last_command_time = None
        self.zero_since = None
        self.last_reason = 'waiting_for_base_command'
        self.last_prepare_success = False
        self.prepare_client = self.create_client(
            Trigger,
            self.pick_prepare_service,
            callback_group=self.callback_group,
        )
        self.clear_client = self.create_client(
            Trigger,
            self.pick_clear_service,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Twist,
            self.cmd_vel_topic,
            self.on_cmd_vel,
            20,
            callback_group=self.callback_group,
        )
        self.create_service(
            Trigger,
            '~/prepare_pick',
            self.on_prepare,
            callback_group=self.callback_group,
        )
        self.create_service(
            Trigger,
            '~/clear_pick',
            self.on_clear,
            callback_group=self.callback_group,
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_publisher = self.create_publisher(
            String, self.status_topic, status_qos
        )
        self.create_timer(
            0.2,
            self.publish_status,
            callback_group=self.callback_group,
        )
        self.get_logger().info(
            'Go2W takeaway interface v1 ready. It can prepare/clear a '
            'target but cannot enable or move either robot.'
        )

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

    def on_cmd_vel(self, message):
        now = time.monotonic()
        self.last_command_time = now
        if twist_is_zero(
            message, self.linear_epsilon, self.angular_epsilon
        ):
            if self.zero_since is None:
                self.zero_since = now
        else:
            self.zero_since = None
            self.last_reason = 'base_command_nonzero'

    def call_trigger(self, client):
        if not client.wait_for_service(timeout_sec=self.downstream_timeout):
            return False, 'Downstream target-input service is unavailable.'
        future = client.call_async(Trigger.Request())
        completed = threading.Event()
        future.add_done_callback(lambda _future: completed.set())
        if not completed.wait(self.downstream_timeout):
            return False, 'Downstream target-input service timed out.'
        try:
            result = future.result()
        except Exception as error:  # pragma: no cover - ROS transport failure
            return False, f'Downstream service failed: {error}'
        if result is None:
            return False, 'Downstream service returned no response.'
        return bool(result.success), result.message

    def on_prepare(self, _request, response):
        ready, reason = base_gate_state(
            time.monotonic(),
            self.last_command_time,
            self.zero_since,
            self.command_timeout,
            self.settle_seconds,
        )
        if not ready:
            self.last_prepare_success = False
            self.last_reason = reason
            response.success = False
            response.message = reason
            return response
        success, message = self.call_trigger(self.prepare_client)
        self.last_prepare_success = success
        self.last_reason = 'target_prepared' if success else message
        response.success = success
        response.message = message
        return response

    def on_clear(self, _request, response):
        success, message = self.call_trigger(self.clear_client)
        self.last_prepare_success = False
        self.last_reason = 'target_cleared' if success else message
        response.success = success
        response.message = message
        return response

    def publish_status(self):
        now = time.monotonic()
        ready, gate_reason = base_gate_state(
            now,
            self.last_command_time,
            self.zero_since,
            self.command_timeout,
            self.settle_seconds,
        )
        payload = {
            'interface_version': 'go2w_takeaway/v1',
            'base_command_ready': ready,
            'base_gate_reason': gate_reason,
            'target_prepared': self.last_prepare_success,
            'state': self.last_reason,
            'cmd_vel_topic': self.cmd_vel_topic,
            'prepare_service': '/go2w_takeaway/prepare_pick',
            'clear_service': '/go2w_takeaway/clear_pick',
            'motion_capability': False,
        }
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = Go2wTakeawayGateway()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            executor.shutdown()
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
