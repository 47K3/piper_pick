#!/usr/bin/env python3
"""Conservative eye-in-hand ArUco translation follower for MoveIt Servo."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import time
from typing import Iterable

import rclpy
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class FollowerConfig:
    """Pure control parameters, separated for deterministic tests."""

    desired_distance: float = 0.30
    proportional_gain: float = 0.50
    deadband: float = 0.012
    max_linear_speed: float = 0.01


def finite_vector(values: Iterable[float]) -> bool:
    """Return true only for a finite three-element vector."""
    vector = tuple(float(value) for value in values)
    return len(vector) == 3 and all(math.isfinite(value) for value in vector)


def vector_distance(left: Vector3, right: Vector3) -> float:
    """Euclidean distance between two three-dimensional vectors."""
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(left, right)))


def deadband_error(value: float, deadband: float) -> float:
    """Remove a symmetric deadband without a discontinuous output jump."""
    magnitude = abs(float(value))
    if magnitude <= deadband:
        return 0.0
    return math.copysign(magnitude - deadband, value)


def rotate_vector_by_quaternion(
    vector: Vector3,
    quaternion_xyzw: tuple[float, float, float, float],
) -> Vector3:
    """Rotate a vector by a normalized XYZW quaternion."""
    if not finite_vector(vector):
        raise ValueError('Vector must contain three finite values.')
    quaternion = tuple(float(value) for value in quaternion_xyzw)
    if len(quaternion) != 4 or not all(math.isfinite(v) for v in quaternion):
        raise ValueError('Quaternion must contain four finite values.')
    norm = math.sqrt(sum(value ** 2 for value in quaternion))
    if norm <= 1.0e-12:
        raise ValueError('Quaternion norm is zero.')
    x, y, z, w = (value / norm for value in quaternion)
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def compute_camera_velocity(
    marker_position: Vector3,
    config: FollowerConfig,
) -> tuple[Vector3, Vector3]:
    """
    Return translational error and bounded camera-frame velocity.

    The ROS optical frame uses +X right, +Y down, and +Z forward. Moving the
    eye-in-hand camera in the same direction as the observed marker position
    reduces that relative position error.
    """
    error = (
        marker_position[0],
        marker_position[1],
        marker_position[2] - config.desired_distance,
    )
    corrected = tuple(
        deadband_error(component, config.deadband) for component in error
    )
    unconstrained_velocity = tuple(
        config.proportional_gain * component for component in corrected
    )
    speed = math.sqrt(
        sum(component ** 2 for component in unconstrained_velocity)
    )
    scale = min(1.0, config.max_linear_speed / speed) if speed > 0.0 else 1.0
    velocity = tuple(component * scale for component in unconstrained_velocity)
    return error, velocity


class EmaVectorFilter:
    """Small exponential moving-average filter for marker translation."""

    def __init__(self, alpha: float) -> None:
        if not 0.0 < alpha <= 1.0:
            raise ValueError('EMA alpha must be in (0, 1].')
        self.alpha = float(alpha)
        self.value: Vector3 | None = None

    def reset(self) -> None:
        self.value = None

    def update(self, sample: Vector3) -> Vector3:
        if not finite_vector(sample):
            raise ValueError('EMA sample must contain three finite values.')
        if self.value is None:
            self.value = tuple(float(value) for value in sample)
            return self.value
        self.value = tuple(
            self.alpha * new + (1.0 - self.alpha) * old
            for new, old in zip(sample, self.value)
        )
        return self.value


class ArucoVisualFollower(Node):
    """Publish locked-by-default MoveIt Servo twists from an ArUco pose."""

    def __init__(self) -> None:
        super().__init__('aruco_visual_follower')
        self.declare_parameter('pose_topic', '/aruco_single/pose')
        self.declare_parameter(
            'command_topic', '/servo_node/delta_twist_cmds'
        )
        self.declare_parameter(
            'debug_twist_topic', '/aruco_follower/debug_twist'
        )
        self.declare_parameter(
            'camera_frame', 'camera_color_optical_frame'
        )
        self.declare_parameter('command_frame', 'tcp_link')
        self.declare_parameter('desired_distance', 0.30)
        self.declare_parameter('proportional_gain', 0.50)
        self.declare_parameter('deadband', 0.012)
        self.declare_parameter('max_linear_speed', 0.01)
        self.declare_parameter('ema_alpha', 0.20)
        self.declare_parameter('marker_timeout', 0.20)
        self.declare_parameter('minimum_marker_range', 0.15)
        self.declare_parameter('maximum_marker_range', 0.60)
        self.declare_parameter('maximum_marker_jump', 0.03)
        self.declare_parameter('stable_position_delta', 0.010)
        self.declare_parameter('stable_frames_before_move', 15)
        self.declare_parameter('control_rate_hz', 30.0)

        self.pose_topic = self._string_parameter('pose_topic')
        self.command_topic = self._string_parameter('command_topic')
        self.debug_twist_topic = self._string_parameter(
            'debug_twist_topic'
        )
        self.camera_frame = self._string_parameter('camera_frame')
        self.command_frame = self._string_parameter('command_frame')
        self.config = FollowerConfig(
            desired_distance=self._positive_float('desired_distance'),
            proportional_gain=self._positive_float('proportional_gain'),
            deadband=self._positive_float('deadband'),
            max_linear_speed=self._positive_float('max_linear_speed'),
        )
        self.marker_timeout = self._positive_float('marker_timeout')
        self.minimum_marker_range = self._positive_float(
            'minimum_marker_range'
        )
        self.maximum_marker_range = self._positive_float(
            'maximum_marker_range'
        )
        self.maximum_marker_jump = self._positive_float(
            'maximum_marker_jump'
        )
        self.stable_position_delta = self._positive_float(
            'stable_position_delta'
        )
        self.stable_frames_before_move = self._positive_int(
            'stable_frames_before_move'
        )
        self.control_rate_hz = self._positive_float('control_rate_hz')
        if self.minimum_marker_range >= self.maximum_marker_range:
            raise ValueError('Marker range bounds are reversed.')
        if self.config.deadband >= self.maximum_marker_jump:
            raise ValueError('Deadband must be below maximum_marker_jump.')

        self.filter = EmaVectorFilter(self._positive_float('ema_alpha'))
        self.raw_marker: Vector3 | None = None
        self.filtered_marker: Vector3 | None = None
        self.latest_pose_monotonic: float | None = None
        self.stable_frames = 0
        self.rejected_frames = 0
        self.tracking_enabled = False
        self.state = 'LOCKED_STARTUP'
        self.last_error: Vector3 = (0.0, 0.0, 0.0)
        self.last_camera_command: Vector3 = (0.0, 0.0, 0.0)
        self.last_command: Vector3 = (0.0, 0.0, 0.0)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.command_publisher = self.create_publisher(
            TwistStamped, self.command_topic, 10
        )
        self.debug_publisher = self.create_publisher(
            TwistStamped, self.debug_twist_topic, 10
        )
        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.status_publisher = self.create_publisher(
            String, '~/status', status_qos
        )
        self.create_subscription(
            PoseStamped, self.pose_topic, self._pose_callback, 10
        )
        self.create_service(
            SetBool, '~/set_tracking_enabled', self._set_enabled_callback
        )
        self.create_timer(1.0 / self.control_rate_hz, self._control_tick)
        self.create_timer(0.5, self._publish_status)
        self._publish_status()
        self.get_logger().warning(
            'ArUco follower started LOCKED; zero twists only until explicitly '
            'enabled after stable marker acquisition.'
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

    def _positive_int(self, name: str) -> int:
        value = self.get_parameter(name).value
        if isinstance(value, bool) or int(value) <= 0:
            raise ValueError(f'{name} must be a positive integer.')
        return int(value)

    @staticmethod
    def _normalized_frame(frame: str) -> str:
        return frame.lstrip('/')

    def _pose_callback(self, message: PoseStamped) -> None:
        message_frame = self._normalized_frame(message.header.frame_id)
        configured_frame = self._normalized_frame(self.camera_frame)
        if message_frame != configured_frame:
            self.rejected_frames += 1
            self.state = 'LOCKED_WRONG_FRAME'
            return
        position = (
            float(message.pose.position.x),
            float(message.pose.position.y),
            float(message.pose.position.z),
        )
        if not finite_vector(position):
            self.rejected_frames += 1
            self.state = 'LOCKED_INVALID_POSE'
            return
        marker_in_range = (
            self.minimum_marker_range <= position[2]
            <= self.maximum_marker_range
        )
        if not marker_in_range:
            self.rejected_frames += 1
            self.state = 'LOCKED_RANGE'
            return
        if self.raw_marker is not None:
            jump = vector_distance(position, self.raw_marker)
            if jump > self.maximum_marker_jump:
                self.rejected_frames += 1
                self.state = 'LOCKED_POSE_JUMP'
                if self.tracking_enabled:
                    self.tracking_enabled = False
                return
            if jump <= self.stable_position_delta:
                self.stable_frames += 1
            else:
                self.stable_frames = 1
        else:
            self.stable_frames = 1

        self.raw_marker = position
        self.filtered_marker = self.filter.update(position)
        self.latest_pose_monotonic = time.monotonic()
        if not self.tracking_enabled:
            self.state = (
                'READY'
                if self.stable_frames >= self.stable_frames_before_move
                else 'ACQUIRING'
            )

    def _marker_age(self, now: float | None = None) -> float:
        if self.latest_pose_monotonic is None:
            return math.inf
        if now is None:
            now = time.monotonic()
        return max(0.0, now - self.latest_pose_monotonic)

    def _set_enabled_callback(self, request, response):
        if request.data:
            if self._marker_age() > self.marker_timeout:
                response.success = False
                response.message = 'Marker pose is missing or stale.'
                return response
            if self.stable_frames < self.stable_frames_before_move:
                response.success = False
                response.message = (
                    f'Need {self.stable_frames_before_move} stable frames; '
                    f'have {self.stable_frames}.'
                )
                return response
            if self._transform_camera_command((0.0, 0.0, 0.0)) is None:
                self.state = 'LOCKED_TF_UNAVAILABLE'
                response.success = False
                response.message = (
                    f'TF {self.camera_frame} -> {self.command_frame} '
                    'is unavailable.'
                )
                return response
            self.tracking_enabled = True
            self.state = 'TRACKING'
            response.success = True
            response.message = 'ArUco translation tracking enabled.'
        else:
            self.tracking_enabled = False
            self.state = 'LOCKED_BY_OPERATOR'
            self.last_camera_command = (0.0, 0.0, 0.0)
            self._publish_twist((0.0, 0.0, 0.0))
            response.success = True
            response.message = 'Tracking locked; zero twist published.'
        self._publish_status()
        return response

    def _transform_camera_command(
        self, command: Vector3
    ) -> Vector3 | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.command_frame,
                self.camera_frame,
                Time(),
            )
        except TransformException:
            return None
        rotation = transform.transform.rotation
        return rotate_vector_by_quaternion(
            command,
            (rotation.x, rotation.y, rotation.z, rotation.w),
        )

    def _control_tick(self) -> None:
        now = time.monotonic()
        if self._marker_age(now) > self.marker_timeout:
            if self.tracking_enabled:
                self.get_logger().error(
                    'Marker timeout; tracking latched off and zero twist sent.'
                )
            self.tracking_enabled = False
            self.state = 'LOCKED_MARKER_TIMEOUT'
            self.last_error = (0.0, 0.0, 0.0)
            self.last_camera_command = (0.0, 0.0, 0.0)
            self._publish_twist((0.0, 0.0, 0.0))
            return
        if not self.tracking_enabled or self.filtered_marker is None:
            self.last_camera_command = (0.0, 0.0, 0.0)
            self._publish_twist((0.0, 0.0, 0.0))
            return
        self.last_error, command = compute_camera_velocity(
            self.filtered_marker, self.config
        )
        self.last_camera_command = command
        transformed_command = self._transform_camera_command(command)
        if transformed_command is None:
            self.get_logger().error(
                f'TF {self.camera_frame} -> {self.command_frame} lost; '
                'tracking latched off.'
            )
            self.tracking_enabled = False
            self.state = 'LOCKED_TF_UNAVAILABLE'
            self.last_camera_command = (0.0, 0.0, 0.0)
            self._publish_twist((0.0, 0.0, 0.0))
            return
        self._publish_twist(transformed_command)

    def _publish_twist(self, command: Vector3) -> None:
        self.last_command = command
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.command_frame
        message.twist.linear.x = command[0]
        message.twist.linear.y = command[1]
        message.twist.linear.z = command[2]
        self.command_publisher.publish(message)
        self.debug_publisher.publish(message)

    @staticmethod
    def _json_vector(vector: Vector3 | None):
        if vector is None:
            return None
        return [round(value, 6) for value in vector]

    def _publish_status(self) -> None:
        payload = {
            'state': self.state,
            'tracking_enabled': self.tracking_enabled,
            'stable_frames': self.stable_frames,
            'required_stable_frames': self.stable_frames_before_move,
            'rejected_frames': self.rejected_frames,
            'marker_age_seconds': round(self._marker_age(), 4),
            'raw_marker_xyz': self._json_vector(self.raw_marker),
            'filtered_marker_xyz': self._json_vector(self.filtered_marker),
            'error_xyz': self._json_vector(self.last_error),
            'camera_command_linear_xyz': self._json_vector(
                self.last_camera_command
            ),
            'command_frame': self.command_frame,
            'command_linear_xyz': self._json_vector(self.last_command),
            'desired_distance': self.config.desired_distance,
        }
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArucoVisualFollower()
    try:
        rclpy.spin(node)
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
