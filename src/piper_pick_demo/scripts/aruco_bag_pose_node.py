#!/usr/bin/env python3
"""Convert a camera fiducial pose into a stable base-frame bag pose."""

from collections import deque
import json
import math
import time

from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


def normalize_quaternion(quaternion):
    """Return a normalized xyzw quaternion."""
    values = tuple(float(value) for value in quaternion)
    norm = math.sqrt(sum(value * value for value in values))
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError('Quaternion is not finite and non-zero')
    return tuple(value / norm for value in values)


def quaternion_multiply(left, right):
    """Multiply two normalized xyzw quaternions."""
    lx, ly, lz, lw = normalize_quaternion(left)
    rx, ry, rz, rw = normalize_quaternion(right)
    return normalize_quaternion((
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ))


def rotate_vector(quaternion, vector):
    """Rotate a three-vector using an xyzw quaternion."""
    qx, qy, qz, qw = normalize_quaternion(quaternion)
    vx, vy, vz = (float(value) for value in vector)
    # Equivalent to q * [v, 0] * conjugate(q), expanded without dependencies.
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def compose_pose(parent_pose, child_translation, child_quaternion):
    """Compose parent->marker and marker->child into parent->child."""
    parent_position, parent_quaternion = parent_pose
    offset = rotate_vector(parent_quaternion, child_translation)
    position = tuple(a + b for a, b in zip(parent_position, offset))
    quaternion = quaternion_multiply(parent_quaternion, child_quaternion)
    return position, quaternion


def quaternion_to_yaw(quaternion):
    """Return ROS fixed-frame yaw for an xyzw quaternion."""
    x, y, z, w = normalize_quaternion(quaternion)
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def angular_distance(left, right):
    """Return the absolute shortest distance between two angles."""
    return abs(math.atan2(math.sin(left - right), math.cos(left - right)))


def average_pose(samples):
    """Average position and quaternion samples and return spread metrics."""
    if not samples:
        raise ValueError('At least one pose sample is required')
    count = float(len(samples))
    mean_position = tuple(
        sum(sample[0][axis] for sample in samples) / count
        for axis in range(3)
    )
    reference = normalize_quaternion(samples[0][1])
    quaternion_sum = [0.0, 0.0, 0.0, 0.0]
    for _, quaternion in samples:
        value = normalize_quaternion(quaternion)
        if sum(a * b for a, b in zip(reference, value)) < 0.0:
            value = tuple(-component for component in value)
        for axis in range(4):
            quaternion_sum[axis] += value[axis]
    mean_quaternion = normalize_quaternion(quaternion_sum)
    position_variance = sum(
        sum((sample[0][axis] - mean_position[axis]) ** 2 for axis in range(3))
        for sample in samples
    ) / count
    mean_yaw = quaternion_to_yaw(mean_quaternion)
    yaw_variance = sum(
        angular_distance(quaternion_to_yaw(sample[1]), mean_yaw) ** 2
        for sample in samples
    ) / count
    return (
        mean_position,
        mean_quaternion,
        math.sqrt(position_variance),
        math.sqrt(yaw_variance),
    )


def pose_to_tuple(pose):
    """Convert a geometry Pose into position/quaternion tuples."""
    return (
        (pose.position.x, pose.position.y, pose.position.z),
        normalize_quaternion((
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )),
    )


def tuple_to_pose(position, quaternion):
    """Convert position and xyzw values into a geometry Pose."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = position
    (
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    ) = normalize_quaternion(quaternion)
    return pose


class ArucoBagPoseNode(Node):
    """Transform, filter, and publish a fiducial-derived bag pose."""

    def __init__(self):
        super().__init__('aruco_bag_pose')
        self.declare_parameter('input_pose_topic', '/aruco_single/pose')
        self.declare_parameter(
            'marker_pose_base_topic',
            '/takeaway_perception/marker_pose_base',
        )
        self.declare_parameter(
            'bag_pose_topic', '/takeaway_perception/bag_pose'
        )
        self.declare_parameter(
            'marker_coordinates_topic',
            '/takeaway_perception/marker_coordinates',
        )
        self.declare_parameter(
            'coordinates_topic', '/takeaway_perception/coordinates'
        )
        self.declare_parameter(
            'status_topic', '/takeaway_perception/status'
        )
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('marker_id', 582)
        self.declare_parameter('marker_to_bag_configured', False)
        self.declare_parameter('marker_to_bag_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter(
            'marker_to_bag_quaternion', [0.0, 0.0, 0.0, 1.0]
        )
        self.declare_parameter('stable_sample_count', 10)
        self.declare_parameter('max_position_std_m', 0.008)
        self.declare_parameter('max_yaw_std_rad', 0.10)
        self.declare_parameter('max_translation_jump_m', 0.08)
        self.declare_parameter('max_rotation_jump_rad', 0.35)
        self.declare_parameter('max_pose_age_seconds', 0.50)
        self.declare_parameter('tf_timeout_seconds', 0.15)
        self.declare_parameter('coordinate_log_period_seconds', 1.0)

        self.input_pose_topic = self._string('input_pose_topic')
        self.marker_pose_base_topic = self._string(
            'marker_pose_base_topic'
        )
        self.bag_pose_topic = self._string('bag_pose_topic')
        self.marker_coordinates_topic = self._string(
            'marker_coordinates_topic'
        )
        self.coordinates_topic = self._string('coordinates_topic')
        self.status_topic = self._string('status_topic')
        self.target_frame = self._string('target_frame').lstrip('/')
        self.marker_id = int(self.get_parameter('marker_id').value)
        self.marker_to_bag_configured = bool(
            self.get_parameter('marker_to_bag_configured').value
        )
        self.marker_to_bag_xyz = self._vector('marker_to_bag_xyz', 3)
        self.marker_to_bag_quaternion = normalize_quaternion(
            self._vector('marker_to_bag_quaternion', 4)
        )
        self.stable_sample_count = self._positive_int(
            'stable_sample_count'
        )
        self.max_position_std_m = self._positive(
            'max_position_std_m'
        )
        self.max_yaw_std_rad = self._positive('max_yaw_std_rad')
        self.max_translation_jump_m = self._positive(
            'max_translation_jump_m'
        )
        self.max_rotation_jump_rad = self._positive(
            'max_rotation_jump_rad'
        )
        self.max_pose_age_seconds = self._positive(
            'max_pose_age_seconds'
        )
        self.tf_timeout_seconds = self._positive('tf_timeout_seconds')
        self.log_period = self._positive('coordinate_log_period_seconds')

        self.samples = deque(maxlen=self.stable_sample_count)
        self.last_raw_pose = None
        self.last_message_monotonic = None
        self.last_log_monotonic = 0.0
        self.last_marker_log_monotonic = 0.0
        self.last_status = 'waiting_for_pose'
        self.last_output = None
        self.position_std = math.inf
        self.yaw_std = math.inf

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        output_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_publisher = self.create_publisher(
            PoseStamped, self.marker_pose_base_topic, output_qos
        )
        self.marker_coordinate_publisher = self.create_publisher(
            Float64MultiArray,
            self.marker_coordinates_topic,
            output_qos,
        )
        self.bag_publisher = self.create_publisher(
            PoseStamped, self.bag_pose_topic, output_qos
        )
        self.coordinate_publisher = self.create_publisher(
            Float64MultiArray, self.coordinates_topic, output_qos
        )
        self.status_publisher = self.create_publisher(
            String, self.status_topic, status_qos
        )
        self.create_subscription(
            PoseStamped, self.input_pose_topic, self.on_pose, output_qos
        )
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info(
            f'Waiting for {self.input_pose_topic}; publishing stable bag '
            f'coordinates in {self.target_frame}.'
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

    def _positive_int(self, name):
        value = self.get_parameter(name).value
        if isinstance(value, bool) or int(value) < 1:
            raise ValueError(f'{name} must be a positive integer')
        return int(value)

    def _vector(self, name, length):
        parameter = self.get_parameter(name).value
        values = tuple(float(value) for value in parameter)
        if len(values) != length or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{name} must contain {length} finite numbers')
        return values

    def message_age(self, message):
        stamp = Time.from_msg(message.header.stamp)
        if stamp.nanoseconds == 0:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds * 1.0e-9

    def on_pose(self, message):
        self.last_message_monotonic = time.monotonic()
        source_frame = message.header.frame_id.lstrip('/')
        if not source_frame:
            self.last_status = 'missing_source_frame'
            return
        age = self.message_age(message)
        if age < -0.10 or age > self.max_pose_age_seconds:
            self.last_status = f'stale_pose:{age:.3f}'
            self.samples.clear()
            return
        try:
            stamp = Time.from_msg(message.header.stamp)
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                stamp,
                timeout=Duration(seconds=self.tf_timeout_seconds),
            )
            marker_pose = do_transform_pose(message.pose, transform)
            marker_tuple = pose_to_tuple(marker_pose)
        except (TransformException, ValueError) as error:
            self.last_status = f'transform_failed:{error}'
            self.samples.clear()
            return

        marker_output = PoseStamped()
        marker_output.header = message.header
        marker_output.header.frame_id = self.target_frame
        marker_output.pose = marker_pose
        self.marker_publisher.publish(marker_output)
        marker_coordinates = Float64MultiArray()
        marker_coordinates.data = (
            list(marker_tuple[0]) + list(marker_tuple[1])
        )
        self.marker_coordinate_publisher.publish(marker_coordinates)
        marker_log_now = time.monotonic()
        if marker_log_now - self.last_marker_log_monotonic >= self.log_period:
            self.last_marker_log_monotonic = marker_log_now
            marker_position = marker_tuple[0]
            self.get_logger().info(
                f'MARKER_COORDINATES frame={self.target_frame} '
                f'x={marker_position[0]:.4f} '
                f'y={marker_position[1]:.4f} '
                f'z={marker_position[2]:.4f} '
                f'yaw={quaternion_to_yaw(marker_tuple[1]):.4f} '
                f'marker_id={self.marker_id}'
            )

        if not self.marker_to_bag_configured:
            self.last_status = 'marker_to_bag_unconfigured'
            self.samples.clear()
            return

        bag_tuple = compose_pose(
            marker_tuple,
            self.marker_to_bag_xyz,
            self.marker_to_bag_quaternion,
        )
        if self.last_raw_pose is not None:
            translation_jump = math.sqrt(sum(
                (a - b) ** 2
                for a, b in zip(bag_tuple[0], self.last_raw_pose[0])
            ))
            rotation_jump = angular_distance(
                quaternion_to_yaw(bag_tuple[1]),
                quaternion_to_yaw(self.last_raw_pose[1]),
            )
            translation_too_large = (
                translation_jump > self.max_translation_jump_m
            )
            rotation_too_large = (
                rotation_jump > self.max_rotation_jump_rad
            )
            if translation_too_large or rotation_too_large:
                self.samples.clear()
                self.last_status = (
                    f'pose_jump:{translation_jump:.3f},'
                    f'{rotation_jump:.3f}'
                )
                self.last_raw_pose = bag_tuple
                return
        self.last_raw_pose = bag_tuple
        self.samples.append(bag_tuple)
        if len(self.samples) < self.stable_sample_count:
            self.last_status = (
                f'collecting:{len(self.samples)}/{self.stable_sample_count}'
            )
            return

        position, quaternion, self.position_std, self.yaw_std = average_pose(
            self.samples
        )
        position_unstable = self.position_std > self.max_position_std_m
        yaw_unstable = self.yaw_std > self.max_yaw_std_rad
        if position_unstable or yaw_unstable:
            self.last_status = (
                f'unstable:{self.position_std:.4f},{self.yaw_std:.4f}'
            )
            return

        output = PoseStamped()
        output.header = message.header
        output.header.frame_id = self.target_frame
        output.pose = tuple_to_pose(position, quaternion)
        self.bag_publisher.publish(output)
        coordinates = Float64MultiArray()
        coordinates.data = list(position) + list(quaternion)
        self.coordinate_publisher.publish(coordinates)
        self.last_output = output
        self.last_status = 'valid'
        now = time.monotonic()
        if now - self.last_log_monotonic >= self.log_period:
            self.last_log_monotonic = now
            self.get_logger().info(
                f'BAG_COORDINATES frame={self.target_frame} '
                f'x={position[0]:.4f} y={position[1]:.4f} '
                f'z={position[2]:.4f} '
                f'yaw={quaternion_to_yaw(quaternion):.4f} '
                f'marker_id={self.marker_id}'
            )

    def publish_status(self):
        age = math.inf
        if self.last_message_monotonic is not None:
            age = time.monotonic() - self.last_message_monotonic
        state_is_valid = self.last_status == 'valid'
        valid = state_is_valid and age <= self.max_pose_age_seconds
        payload = {
            'interface_version': 'takeaway_perception/v1',
            'valid': valid,
            'state': self.last_status,
            'marker_id': self.marker_id,
            'marker_to_bag_configured': self.marker_to_bag_configured,
            'target_frame': self.target_frame,
            'sample_count': len(self.samples),
            'position_std_m': (
                None if not math.isfinite(self.position_std)
                else round(self.position_std, 6)
            ),
            'yaw_std_rad': (
                None if not math.isfinite(self.yaw_std)
                else round(self.yaw_std, 6)
            ),
            'input_age_seconds': (
                None if not math.isfinite(age) else round(age, 4)
            ),
        }
        if self.last_output is not None:
            pose = self.last_output.pose
            payload['coordinates_xyz_qxyzw'] = [
                round(value, 6) for value in (
                    pose.position.x,
                    pose.position.y,
                    pose.position.z,
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                )
            ]
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoBagPoseNode()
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
            # ros2 launch can forward another SIGINT while entities are
            # already being destroyed.  Treat that as a normal shutdown.
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
