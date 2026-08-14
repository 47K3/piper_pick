#!/usr/bin/env python3
"""Validate and latch a perception pose for the MoveIt pick program."""

import copy
import json
import math
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger


def finite_pose(message):
    """Return true when every position and orientation component is finite."""
    pose = message.pose
    values = (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    )
    if not all(math.isfinite(value) for value in values):
        return False
    quaternion_norm = math.sqrt(sum(value * value for value in values[3:]))
    return quaternion_norm > 1.0e-6


def validate_target(message, expected_frame, workspace, age_seconds):
    """Validate a bag target and return (valid, reason)."""
    if message is None:
        return False, 'No perception pose has been received.'
    if message.header.frame_id.lstrip('/') != expected_frame.lstrip('/'):
        return False, (
            f'Expected frame {expected_frame}; got {message.header.frame_id}.'
        )
    if not finite_pose(message):
        return False, 'Pose contains invalid numbers or quaternion.'
    if not math.isfinite(age_seconds) or age_seconds < -0.10:
        return False, f'Pose timestamp is invalid (age={age_seconds:.3f}s).'
    x, y, z = (
        message.pose.position.x,
        message.pose.position.y,
        message.pose.position.z,
    )
    minimum, maximum = workspace
    if not all(
        lower <= value <= upper
        for value, lower, upper in zip((x, y, z), minimum, maximum)
    ):
        return False, (
            f'Pose ({x:.3f}, {y:.3f}, {z:.3f}) is outside the '
            'configured workspace.'
        )
    return True, 'ok'


class TakeawayPickInputNode(Node):
    """Provide a supervised snapshot between perception and manipulation."""

    def __init__(self):
        super().__init__('takeaway_pick_input')
        self.declare_parameter(
            'input_pose_topic', '/takeaway_perception/bag_pose'
        )
        self.declare_parameter(
            'target_pose_topic', '/takeaway_pick/target_pose'
        )
        self.declare_parameter(
            'status_topic', '/takeaway_pick_input/status'
        )
        self.declare_parameter('expected_frame', 'base_link')
        self.declare_parameter('max_pose_age_seconds', 1.0)
        self.declare_parameter('workspace_min', [0.30, -0.25, -0.20])
        self.declare_parameter('workspace_max', [0.65, 0.25, 0.30])

        self.input_pose_topic = self._string('input_pose_topic')
        self.target_pose_topic = self._string('target_pose_topic')
        self.status_topic = self._string('status_topic')
        self.expected_frame = self._string('expected_frame').lstrip('/')
        self.max_pose_age = self._positive('max_pose_age_seconds')
        self.workspace = (
            self._vector('workspace_min'),
            self._vector('workspace_max'),
        )
        if any(
            lower >= upper
            for lower, upper in zip(*self.workspace)
        ):
            raise ValueError('workspace_min must be below workspace_max')

        input_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.target_publisher = self.create_publisher(
            PoseStamped, self.target_pose_topic, latched_qos
        )
        self.status_publisher = self.create_publisher(
            String, self.status_topic, latched_qos
        )
        self.create_subscription(
            PoseStamped,
            self.input_pose_topic,
            self.on_pose,
            input_qos,
        )
        self.create_service(Trigger, '~/prepare', self.on_prepare)
        self.create_service(Trigger, '~/clear', self.on_clear)
        self.create_timer(0.2, self.publish_status)

        self.latest_pose = None
        self.latest_received_monotonic = None
        self.prepared_pose = None
        self.last_reason = 'waiting_for_perception'
        self.get_logger().info(
            f'Input adapter ready: {self.input_pose_topic} -> '
            f'{self.target_pose_topic}; call ~/prepare to latch a target.'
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

    def _vector(self, name):
        parameter = self.get_parameter(name).value
        values = tuple(float(value) for value in parameter)
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{name} must contain three finite numbers')
        return values

    def pose_age(self, message):
        if message is None:
            return math.inf
        stamp = Time.from_msg(message.header.stamp)
        if stamp.nanoseconds == 0:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds * 1.0e-9

    def on_pose(self, message):
        self.latest_pose = copy.deepcopy(message)
        self.latest_received_monotonic = time.monotonic()
        valid, reason = validate_target(
            self.latest_pose,
            self.expected_frame,
            self.workspace,
            self.pose_age(self.latest_pose),
        )
        self.last_reason = 'perception_ready' if valid else reason

    def on_prepare(self, _request, response):
        age = self.pose_age(self.latest_pose)
        valid, reason = validate_target(
            self.latest_pose,
            self.expected_frame,
            self.workspace,
            age,
        )
        if valid and age > self.max_pose_age:
            valid = False
            reason = (
                f'Perception pose is stale: {age:.3f}s > '
                f'{self.max_pose_age:.3f}s.'
            )
        if not valid:
            self.last_reason = reason
            response.success = False
            response.message = reason
            return response

        self.prepared_pose = copy.deepcopy(self.latest_pose)
        self.target_publisher.publish(self.prepared_pose)
        pose = self.prepared_pose.pose.position
        self.last_reason = 'target_prepared'
        response.success = True
        response.message = (
            f'Prepared {self.expected_frame} bag target x={pose.x:.4f}, '
            f'y={pose.y:.4f}, z={pose.z:.4f}. This does not execute motion.'
        )
        self.get_logger().warning(response.message)
        return response

    def on_clear(self, _request, response):
        self.prepared_pose = None
        self.last_reason = 'target_cleared'
        response.success = True
        response.message = 'Prepared target cleared; no motion was sent.'
        return response

    def publish_status(self):
        age = self.pose_age(self.latest_pose)
        payload = {
            'interface_version': 'takeaway_pick_input/v1',
            'state': self.last_reason,
            'prepared': self.prepared_pose is not None,
            'input_topic': self.input_pose_topic,
            'target_topic': self.target_pose_topic,
            'expected_frame': self.expected_frame,
            'pose_age_seconds': (
                None if not math.isfinite(age) else round(age, 4)
            ),
            'fresh': math.isfinite(age) and age <= self.max_pose_age,
        }
        if self.prepared_pose is not None:
            pose = self.prepared_pose.pose
            payload['prepared_xyz'] = [
                round(pose.position.x, 6),
                round(pose.position.y, 6),
                round(pose.position.z, 6),
            ]
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = TakeawayPickInputNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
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
