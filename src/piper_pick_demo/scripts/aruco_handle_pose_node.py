#!/usr/bin/env python3
"""Estimate a takeaway-bag handle pose from a body-mounted ArUco marker."""

from collections import deque
import json
import math
from pathlib import Path
import sys
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


# The two executables are installed in the same libexec directory.  Adding the
# source directory also keeps direct source-tree tests and development runs
# working without creating a second copy of the pose math.
SCRIPT_DIRECTORY = Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))

from aruco_bag_pose_node import angular_distance  # noqa: E402
from aruco_bag_pose_node import average_pose  # noqa: E402
from aruco_bag_pose_node import compose_pose  # noqa: E402
from aruco_bag_pose_node import pose_to_tuple  # noqa: E402
from aruco_bag_pose_node import quaternion_to_yaw  # noqa: E402
from aruco_bag_pose_node import tuple_to_pose  # noqa: E402


def pose_values(pose):
    """Return pose values as xyz + xyzw for messages and status output."""
    return (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    )


class ArucoHandlePoseNode(Node):
    """Compose marker->handle and publish camera/base handle coordinates."""

    def __init__(self):
        super().__init__('aruco_handle_pose')
        self.declare_parameter('input_pose_topic', '/aruco_single/pose')
        self.declare_parameter(
            'marker_pose_camera_topic',
            '/takeaway_perception/marker_pose_camera',
        )
        self.declare_parameter(
            'handle_pose_camera_topic',
            '/takeaway_perception/handle_pose_camera',
        )
        self.declare_parameter(
            'handle_coordinates_camera_topic',
            '/takeaway_perception/handle_coordinates_camera',
        )
        self.declare_parameter(
            'handle_pose_base_raw_topic',
            '/takeaway_perception/handle_pose_base_raw',
        )
        self.declare_parameter(
            'handle_pose_base_topic',
            '/takeaway_perception/handle_pose_base',
        )
        self.declare_parameter(
            'handle_coordinates_base_topic',
            '/takeaway_perception/handle_coordinates_base',
        )
        self.declare_parameter(
            'status_topic', '/takeaway_perception/handle_status'
        )
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('marker_id', 582)
        self.declare_parameter('marker_to_handle_configured', False)
        self.declare_parameter('marker_to_handle_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter(
            'marker_to_handle_quaternion', [0.0, 0.0, 0.0, 1.0]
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
        self.marker_pose_camera_topic = self._string(
            'marker_pose_camera_topic'
        )
        self.handle_pose_camera_topic = self._string(
            'handle_pose_camera_topic'
        )
        self.handle_coordinates_camera_topic = self._string(
            'handle_coordinates_camera_topic'
        )
        self.handle_pose_base_raw_topic = self._string(
            'handle_pose_base_raw_topic'
        )
        self.handle_pose_base_topic = self._string(
            'handle_pose_base_topic'
        )
        self.handle_coordinates_base_topic = self._string(
            'handle_coordinates_base_topic'
        )
        self.status_topic = self._string('status_topic')
        self.target_frame = self._string('target_frame').lstrip('/')
        self.marker_id = int(self.get_parameter('marker_id').value)
        configured = self.get_parameter(
            'marker_to_handle_configured'
        ).value
        if not isinstance(configured, bool):
            raise ValueError('marker_to_handle_configured must be boolean')
        self.marker_to_handle_configured = configured
        self.marker_to_handle_xyz = self._vector(
            'marker_to_handle_xyz', 3
        )
        self.marker_to_handle_quaternion = self._vector(
            'marker_to_handle_quaternion', 4
        )
        # compose_pose validates and normalizes the quaternion when used.
        if math.sqrt(sum(
            value * value for value in self.marker_to_handle_quaternion
        )) < 1.0e-9:
            raise ValueError(
                'marker_to_handle_quaternion must have non-zero norm'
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
        self.log_period = self._positive(
            'coordinate_log_period_seconds'
        )

        self.samples = deque(maxlen=self.stable_sample_count)
        self.last_raw_base_tuple = None
        self.last_message_monotonic = None
        self.last_status = 'waiting_for_marker'
        self.last_camera_pose = None
        self.last_base_pose = None
        self.last_stable_pose = None
        self.position_std = math.inf
        self.yaw_std = math.inf
        self.last_log_monotonic = 0.0
        self.filter_reset_count = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        reliable = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_camera_publisher = self.create_publisher(
            PoseStamped, self.marker_pose_camera_topic, reliable
        )
        self.handle_camera_publisher = self.create_publisher(
            PoseStamped, self.handle_pose_camera_topic, reliable
        )
        self.handle_camera_coordinates_publisher = self.create_publisher(
            Float64MultiArray,
            self.handle_coordinates_camera_topic,
            reliable,
        )
        self.handle_base_raw_publisher = self.create_publisher(
            PoseStamped, self.handle_pose_base_raw_topic, reliable
        )
        self.handle_base_publisher = self.create_publisher(
            PoseStamped, self.handle_pose_base_topic, latched
        )
        self.handle_base_coordinates_publisher = self.create_publisher(
            Float64MultiArray,
            self.handle_coordinates_base_topic,
            reliable,
        )
        self.status_publisher = self.create_publisher(
            String, self.status_topic, latched
        )
        self.create_subscription(
            PoseStamped, self.input_pose_topic, self.on_pose, reliable
        )
        self.create_service(Trigger, '~/reset_filter', self.reset_filter)
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info(
            f'Waiting for marker {self.marker_id} on '
            f'{self.input_pose_topic}; handle target frame is '
            f'{self.target_frame}.'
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
        values = tuple(
            float(value) for value in self.get_parameter(name).value
        )
        if len(values) != length or not all(
            math.isfinite(value) for value in values
        ):
            raise ValueError(f'{name} must contain {length} finite numbers')
        return values

    def message_age(self, message):
        stamp = Time.from_msg(message.header.stamp)
        if stamp.nanoseconds == 0:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds * 1.0e-9

    @staticmethod
    def coordinate_message(pose):
        message = Float64MultiArray()
        message.data = list(pose_values(pose))
        return message

    def reset_filter(self, _request, response):
        self.samples.clear()
        self.last_raw_base_tuple = None
        self.last_stable_pose = None
        self.position_std = math.inf
        self.yaw_std = math.inf
        self.last_status = 'filter_reset_waiting_for_fresh_samples'
        self.filter_reset_count += 1
        response.success = True
        response.message = (
            'Stable handle filter cleared; collecting fresh samples.'
        )
        return response

    def on_pose(self, message):
        self.last_message_monotonic = time.monotonic()
        source_frame = message.header.frame_id.lstrip('/')
        if not source_frame:
            self.last_status = 'missing_source_frame'
            return

        marker_camera = PoseStamped()
        marker_camera.header.stamp = message.header.stamp
        marker_camera.header.frame_id = message.header.frame_id
        marker_camera.pose = message.pose
        self.marker_camera_publisher.publish(marker_camera)

        age = self.message_age(message)
        if age < -0.10 or age > self.max_pose_age_seconds:
            self.last_status = f'stale_pose:{age:.3f}'
            self.samples.clear()
            return
        if not self.marker_to_handle_configured:
            self.last_status = 'marker_to_handle_unconfigured'
            self.samples.clear()
            return

        try:
            handle_camera_tuple = compose_pose(
                pose_to_tuple(message.pose),
                self.marker_to_handle_xyz,
                self.marker_to_handle_quaternion,
            )
            handle_camera = PoseStamped()
            handle_camera.header.stamp = message.header.stamp
            handle_camera.header.frame_id = message.header.frame_id
            handle_camera.pose = tuple_to_pose(*handle_camera_tuple)
        except ValueError as error:
            self.last_status = f'invalid_marker_pose:{error}'
            self.samples.clear()
            return

        self.handle_camera_publisher.publish(handle_camera)
        self.handle_camera_coordinates_publisher.publish(
            self.coordinate_message(handle_camera.pose)
        )
        self.last_camera_pose = handle_camera

        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time.from_msg(message.header.stamp),
                timeout=Duration(seconds=self.tf_timeout_seconds),
            )
            handle_base_pose = do_transform_pose(
                handle_camera.pose, transform
            )
            handle_base_tuple = pose_to_tuple(handle_base_pose)
        except (TransformException, ValueError) as error:
            self.last_status = f'transform_failed:{error}'
            self.samples.clear()
            return

        handle_base = PoseStamped()
        handle_base.header.stamp = message.header.stamp
        handle_base.header.frame_id = self.target_frame
        handle_base.pose = handle_base_pose
        self.handle_base_raw_publisher.publish(handle_base)
        self.last_base_pose = handle_base

        if self.last_raw_base_tuple is not None:
            translation_jump = math.sqrt(sum(
                (left - right) ** 2
                for left, right in zip(
                    handle_base_tuple[0], self.last_raw_base_tuple[0]
                )
            ))
            rotation_jump = angular_distance(
                quaternion_to_yaw(handle_base_tuple[1]),
                quaternion_to_yaw(self.last_raw_base_tuple[1]),
            )
            if (
                translation_jump > self.max_translation_jump_m
                or rotation_jump > self.max_rotation_jump_rad
            ):
                self.samples.clear()
                self.last_raw_base_tuple = handle_base_tuple
                self.last_status = (
                    f'pose_jump:{translation_jump:.3f},'
                    f'{rotation_jump:.3f}'
                )
                return
        self.last_raw_base_tuple = handle_base_tuple
        self.samples.append(handle_base_tuple)
        if len(self.samples) < self.stable_sample_count:
            self.last_status = (
                f'collecting:{len(self.samples)}/'
                f'{self.stable_sample_count}'
            )
            return

        position, quaternion, self.position_std, self.yaw_std = average_pose(
            self.samples
        )
        if (
            self.position_std > self.max_position_std_m
            or self.yaw_std > self.max_yaw_std_rad
        ):
            self.last_status = (
                f'unstable:{self.position_std:.4f},{self.yaw_std:.4f}'
            )
            return

        stable = PoseStamped()
        stable.header.stamp = handle_base.header.stamp
        stable.header.frame_id = handle_base.header.frame_id
        stable.pose = tuple_to_pose(position, quaternion)
        self.handle_base_publisher.publish(stable)
        self.handle_base_coordinates_publisher.publish(
            self.coordinate_message(stable.pose)
        )
        self.last_stable_pose = stable
        self.last_status = 'valid'

        now = time.monotonic()
        if now - self.last_log_monotonic >= self.log_period:
            self.last_log_monotonic = now
            camera_position = handle_camera_tuple[0]
            self.get_logger().info(
                'HANDLE_COORDINATES '
                f'camera[{source_frame}]=('
                f'{camera_position[0]:.4f}, '
                f'{camera_position[1]:.4f}, '
                f'{camera_position[2]:.4f}) '
                f'base[{self.target_frame}]=('
                f'{position[0]:.4f}, {position[1]:.4f}, '
                f'{position[2]:.4f}) '
                f'yaw={quaternion_to_yaw(quaternion):.4f}'
            )

    def publish_status(self):
        input_age = math.inf
        if self.last_message_monotonic is not None:
            input_age = time.monotonic() - self.last_message_monotonic
        valid = (
            self.last_status == 'valid'
            and input_age <= self.max_pose_age_seconds
        )
        payload = {
            'interface_version': 'takeaway_handle_perception/v1',
            'valid': valid,
            'state': self.last_status,
            'marker_id': self.marker_id,
            'marker_to_handle_configured': (
                self.marker_to_handle_configured
            ),
            'target_semantics': 'handle_apex',
            'target_frame': self.target_frame,
            'sample_count': len(self.samples),
            'filter_reset_count': self.filter_reset_count,
            'position_std_m': (
                None if not math.isfinite(self.position_std)
                else round(self.position_std, 6)
            ),
            'yaw_std_rad': (
                None if not math.isfinite(self.yaw_std)
                else round(self.yaw_std, 6)
            ),
            'input_age_seconds': (
                None if not math.isfinite(input_age)
                else round(input_age, 4)
            ),
        }
        if self.last_camera_pose is not None:
            payload['handle_camera_frame'] = (
                self.last_camera_pose.header.frame_id
            )
            payload['handle_camera_xyz_qxyzw'] = [
                round(value, 6)
                for value in pose_values(self.last_camera_pose.pose)
            ]
        if self.last_stable_pose is not None:
            payload['handle_base_xyz_qxyzw'] = [
                round(value, 6)
                for value in pose_values(self.last_stable_pose.pose)
            ]
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.status_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoHandlePoseNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # ROS 2 Humble may invalidate the context just before the executor
        # observes SIGINT, yielding RCLError instead of ExternalShutdownException.
        # Suppress only that shutdown race; real runtime failures still escape.
        if rclpy.ok():
            raise
    finally:
        try:
            executor.shutdown()
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
