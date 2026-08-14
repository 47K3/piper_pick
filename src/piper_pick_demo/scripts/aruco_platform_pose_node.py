#!/usr/bin/env python3
"""Gate a side-mounted ArUco marker into a stable platform-top pose."""

from collections import Counter, deque
import json
import math
from pathlib import Path
import sys
import time

import cv2
from cv_bridge import CvBridge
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
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


SCRIPT_DIRECTORY = Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))

from aruco_bag_pose_node import angular_distance  # noqa: E402
from aruco_bag_pose_node import average_pose  # noqa: E402
from aruco_bag_pose_node import compose_pose  # noqa: E402
from aruco_bag_pose_node import normalize_quaternion  # noqa: E402
from aruco_bag_pose_node import pose_to_tuple  # noqa: E402
from aruco_bag_pose_node import quaternion_multiply  # noqa: E402
from aruco_bag_pose_node import quaternion_to_yaw  # noqa: E402
from aruco_bag_pose_node import rotate_vector  # noqa: E402
from aruco_bag_pose_node import tuple_to_pose  # noqa: E402


def matching_marker_count(ids, marker_id):
    """Count one requested marker ID in OpenCV detector output."""
    if ids is None:
        return 0
    return sum(int(value) == int(marker_id) for value in ids.reshape(-1))


def marker_candidate_reason(
    matching_count,
    image_count_fresh,
    marker_distance_to_tcp,
    minimum_marker_distance_to_tcp,
):
    """Return the duplicate/self-marker gate decision."""
    if not image_count_fresh:
        return False, 'marker_count_stale'
    if matching_count == 0:
        return False, 'platform_marker_not_visible'
    if matching_count > 1:
        return False, 'ambiguous_multiple_marker_582'
    if marker_distance_to_tcp < minimum_marker_distance_to_tcp:
        return False, 'marker_too_close_to_carried_bag'
    return True, 'candidate_accepted'


def periodic_check_due(last_check, now, period):
    """Return true when a throttled image-side marker check is due."""
    return last_check is None or now - last_check + 1.0e-12 >= period


def local_z_alignment(quaternion):
    """Return platform-frame local-Z alignment with base-frame +Z."""
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1.0e-12:
        return -1.0
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return 1.0 - 2.0 * (x * x + y * y)


def level_upright_platform_pose(
    marker_pose,
    marker_to_top_translation,
    marker_to_top_quaternion,
):
    """Level a known upright pedestal while retaining marker-derived yaw."""
    _raw_position, raw_top_quaternion = compose_pose(
        marker_pose,
        marker_to_top_translation,
        marker_to_top_quaternion,
    )
    top_x_axis = rotate_vector(raw_top_quaternion, (1.0, 0.0, 0.0))
    horizontal_norm = math.hypot(top_x_axis[0], top_x_axis[1])
    if horizontal_norm < 0.80:
        raise ValueError('platform local X axis is insufficiently horizontal')
    yaw = math.atan2(top_x_axis[1], top_x_axis[0])
    half_yaw = yaw / 2.0
    level_top_quaternion = (
        0.0,
        0.0,
        math.sin(half_yaw),
        math.cos(half_yaw),
    )

    marker_to_top = normalize_quaternion(marker_to_top_quaternion)
    top_to_marker = (
        -marker_to_top[0],
        -marker_to_top[1],
        -marker_to_top[2],
        marker_to_top[3],
    )
    level_marker_quaternion = quaternion_multiply(
        level_top_quaternion,
        top_to_marker,
    )
    offset = rotate_vector(
        level_marker_quaternion,
        marker_to_top_translation,
    )
    marker_position = marker_pose[0]
    level_top_position = tuple(
        marker_position[axis] + offset[axis]
        for axis in range(3)
    )
    return level_top_position, level_top_quaternion


class ArucoPlatformPoseNode(Node):
    """Publish a stable platform top centre only during a guarded scan."""

    def __init__(self):
        super().__init__('aruco_platform_pose')
        self.declare_parameter('input_pose_topic', '/aruco_single/pose')
        self.declare_parameter(
            'image_topic', '/d435/camera/color/image_raw'
        )
        self.declare_parameter(
            'platform_pose_raw_topic',
            '/takeaway_platform/top_center_pose_base_raw',
        )
        self.declare_parameter(
            'platform_pose_topic',
            '/takeaway_platform/top_center_pose_base',
        )
        self.declare_parameter(
            'status_topic', '/takeaway_platform/status'
        )
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('tcp_frame', 'tcp_link')
        self.declare_parameter('marker_id', 582)
        self.declare_parameter(
            'marker_to_top_configured', False
        )
        self.declare_parameter(
            'marker_to_top_xyz', [0.0, 0.0, 0.0]
        )
        self.declare_parameter(
            'marker_to_top_quaternion', [0.0, 0.0, 0.0, 1.0]
        )
        self.declare_parameter('stable_sample_count', 12)
        self.declare_parameter('max_position_std_m', 0.008)
        self.declare_parameter('max_yaw_std_rad', 0.10)
        self.declare_parameter('max_translation_jump_m', 0.06)
        self.declare_parameter('max_rotation_jump_rad', 0.30)
        self.declare_parameter('max_pose_age_seconds', 0.50)
        self.declare_parameter('marker_count_max_age_seconds', 0.40)
        self.declare_parameter('image_check_period_seconds', 0.10)
        self.declare_parameter('tf_timeout_seconds', 0.15)
        self.declare_parameter('minimum_marker_distance_to_tcp', 0.25)
        self.declare_parameter('maximum_platform_tilt_rad', 0.30)
        self.declare_parameter(
            'level_platform_from_upright_side_marker', True
        )
        self.declare_parameter(
            'workspace_min', [-0.55, -0.55, -0.35]
        )
        self.declare_parameter(
            'workspace_max', [0.90, 0.55, 0.75]
        )

        self.input_pose_topic = self._string('input_pose_topic')
        self.image_topic = self._string('image_topic')
        self.platform_pose_raw_topic = self._string(
            'platform_pose_raw_topic'
        )
        self.platform_pose_topic = self._string('platform_pose_topic')
        self.status_topic = self._string('status_topic')
        self.target_frame = self._string('target_frame').lstrip('/')
        self.tcp_frame = self._string('tcp_frame').lstrip('/')
        self.marker_id = int(self.get_parameter('marker_id').value)
        configured = self.get_parameter('marker_to_top_configured').value
        if not isinstance(configured, bool):
            raise ValueError('marker_to_top_configured must be boolean')
        self.marker_to_top_configured = configured
        self.marker_to_top_xyz = self._vector('marker_to_top_xyz', 3)
        self.marker_to_top_quaternion = self._vector(
            'marker_to_top_quaternion', 4
        )
        if math.sqrt(sum(
            value * value for value in self.marker_to_top_quaternion
        )) < 1.0e-9:
            raise ValueError(
                'marker_to_top_quaternion must have non-zero norm'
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
        self.marker_count_max_age_seconds = self._positive(
            'marker_count_max_age_seconds'
        )
        self.image_check_period_seconds = self._positive(
            'image_check_period_seconds'
        )
        if (
            self.image_check_period_seconds
            >= self.marker_count_max_age_seconds
        ):
            raise ValueError(
                'image_check_period_seconds must be below '
                'marker_count_max_age_seconds'
            )
        self.tf_timeout_seconds = self._positive('tf_timeout_seconds')
        self.minimum_marker_distance_to_tcp = self._positive(
            'minimum_marker_distance_to_tcp'
        )
        self.maximum_platform_tilt_rad = self._positive(
            'maximum_platform_tilt_rad'
        )
        if self.maximum_platform_tilt_rad > 0.35:
            raise ValueError('maximum_platform_tilt_rad must not exceed 0.35')
        level_platform = self.get_parameter(
            'level_platform_from_upright_side_marker'
        ).value
        if not isinstance(level_platform, bool):
            raise ValueError(
                'level_platform_from_upright_side_marker must be boolean'
            )
        self.level_platform_from_upright_side_marker = level_platform
        self.workspace_min = self._vector('workspace_min', 3)
        self.workspace_max = self._vector('workspace_max', 3)
        if not all(
            lower < upper
            for lower, upper in zip(self.workspace_min, self.workspace_max)
        ):
            raise ValueError('workspace_min must be below workspace_max')

        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.Dictionary_get(
            cv2.aruco.DICT_ARUCO_ORIGINAL
        )
        self.detector_parameters = cv2.aruco.DetectorParameters_create()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.samples = deque(maxlen=self.stable_sample_count)
        self.active = False
        self.matching_count = 0
        self.last_image_count_monotonic = None
        self.last_image_check_monotonic = None
        self.last_raw_tuple = None
        self.last_status = 'inactive'
        self.last_message_monotonic = None
        self.position_std = math.inf
        self.yaw_std = math.inf
        self.filter_reset_count = 0
        self.raw_platform_tilt_rad = None
        self.latest_tf_fallback_count = 0
        self.pose_callback_count = 0
        self.accepted_pose_count = 0
        self.last_pose_age_seconds = None
        self.maximum_pose_age_observed_seconds = None
        self.reset_reason_counts = Counter()

        reliable = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        reliable_latest = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        image_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.raw_publisher = self.create_publisher(
            PoseStamped, self.platform_pose_raw_topic, reliable
        )
        self.pose_publisher = self.create_publisher(
            PoseStamped, self.platform_pose_topic, latched
        )
        self.status_publisher = self.create_publisher(
            String, self.status_topic, latched
        )
        self.create_subscription(
            Image, self.image_topic, self.on_image, image_qos
        )
        self.create_subscription(
            PoseStamped,
            self.input_pose_topic,
            self.on_pose,
            reliable_latest,
        )
        self.create_service(Trigger, '~/start', self.start)
        self.create_service(Trigger, '~/reset_filter', self.reset_filter)
        self.create_service(Trigger, '~/stop', self.stop)
        self.create_timer(0.2, self.publish_status)
        self.get_logger().info(
            'Platform marker gate is inactive until ~/start; marker 582 '
            'must be unique in the image and outside the carried-bag '
            'exclusion radius. Marker pose is transformed from the current '
            'camera optical frame into base_link before the marker-to-top '
            'offset is applied, so wrist/image roll is compensated by TF.'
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

    def clear_samples(self, state):
        self.samples.clear()
        self.last_raw_tuple = None
        self.position_std = math.inf
        self.yaw_std = math.inf
        self.last_status = state
        self.filter_reset_count += 1
        self.reset_reason_counts[state] += 1

    def start(self, _request, response):
        if not self.marker_to_top_configured:
            response.success = False
            response.message = (
                'marker_to_top_configured is false; measure the rectangular '
                'platform marker-to-top transform before real placement'
            )
            self.last_status = 'marker_to_top_unconfigured'
            return response
        self.active = True
        self.matching_count = 0
        self.last_image_count_monotonic = None
        self.last_image_check_monotonic = None
        self.clear_samples('scanning')
        response.success = True
        response.message = 'platform marker scan activated'
        return response

    def reset_filter(self, _request, response):
        if not self.active:
            response.success = False
            response.message = 'platform marker scan is inactive'
            return response
        self.clear_samples('collecting')
        response.success = True
        response.message = 'motion-contaminated platform samples cleared'
        return response

    def stop(self, _request, response):
        self.active = False
        self.clear_samples('inactive')
        response.success = True
        response.message = 'platform marker scan stopped'
        return response

    def on_image(self, message):
        if not self.active:
            return
        now = time.monotonic()
        if not periodic_check_due(
            self.last_image_check_monotonic,
            now,
            self.image_check_period_seconds,
        ):
            return
        self.last_image_check_monotonic = now
        try:
            image = self.bridge.imgmsg_to_cv2(
                message, desired_encoding='mono8'
            )
            _corners, ids, _rejected = cv2.aruco.detectMarkers(
                image,
                self.dictionary,
                parameters=self.detector_parameters,
            )
        except Exception as error:  # cv_bridge/OpenCV boundary
            reason = f'image_decode_failed:{error}'
            if self.samples or self.last_status != reason:
                self.clear_samples(reason)
            return
        self.matching_count = matching_marker_count(ids, self.marker_id)
        self.last_image_count_monotonic = time.monotonic()
        if self.matching_count != 1:
            reason = (
                'ambiguous_multiple_marker_582'
                if self.matching_count > 1
                else 'platform_marker_not_visible'
            )
            if self.samples or self.last_status != reason:
                self.clear_samples(reason)

    def marker_count_fresh(self):
        if self.last_image_count_monotonic is None:
            return False
        return (
            time.monotonic() - self.last_image_count_monotonic
            <= self.marker_count_max_age_seconds
        )

    def message_age(self, message):
        stamp = Time.from_msg(message.header.stamp)
        if stamp.nanoseconds == 0:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds * 1.0e-9

    def marker_distance_to_tcp(self, marker_pose, stamp):
        transform = self.lookup_transform_allow_latest(
            self.target_frame, self.tcp_frame, stamp
        )
        tcp = transform.transform.translation
        return math.sqrt(
            (marker_pose.position.x - tcp.x) ** 2
            + (marker_pose.position.y - tcp.y) ** 2
            + (marker_pose.position.z - tcp.z) ** 2
        )

    def lookup_transform_allow_latest(self, target, source, stamp):
        try:
            return self.tf_buffer.lookup_transform(
                target,
                source,
                stamp,
                timeout=Duration(seconds=self.tf_timeout_seconds),
            )
        except TransformException as exact_error:
            try:
                transform = self.tf_buffer.lookup_transform(
                    target,
                    source,
                    Time(),
                    timeout=Duration(seconds=self.tf_timeout_seconds),
                )
            except TransformException:
                raise exact_error
            self.latest_tf_fallback_count += 1
            return transform

    def on_pose(self, message):
        if not self.active or not self.marker_to_top_configured:
            return
        self.pose_callback_count += 1
        age = self.message_age(message)
        self.last_pose_age_seconds = age
        if math.isfinite(age):
            if self.maximum_pose_age_observed_seconds is None:
                self.maximum_pose_age_observed_seconds = age
            else:
                self.maximum_pose_age_observed_seconds = max(
                    self.maximum_pose_age_observed_seconds, age
                )
        if age < -0.10 or age > self.max_pose_age_seconds:
            self.clear_samples(f'stale_pose:{age:.3f}')
            return
        source_frame = message.header.frame_id.lstrip('/')
        if not source_frame:
            self.clear_samples('marker_pose_has_no_frame')
            return
        try:
            transform = self.lookup_transform_allow_latest(
                self.target_frame,
                source_frame,
                Time.from_msg(message.header.stamp),
            )
            marker_base = do_transform_pose(message.pose, transform)
            distance = self.marker_distance_to_tcp(
                marker_base, Time.from_msg(message.header.stamp)
            )
        except TransformException as error:
            self.clear_samples(f'transform_failed:{error}')
            return

        accepted, reason = marker_candidate_reason(
            self.matching_count,
            self.marker_count_fresh(),
            distance,
            self.minimum_marker_distance_to_tcp,
        )
        if not accepted:
            self.clear_samples(reason)
            return

        try:
            raw_top_tuple = compose_pose(
                pose_to_tuple(marker_base),
                self.marker_to_top_xyz,
                self.marker_to_top_quaternion,
            )
        except ValueError as error:
            self.clear_samples(f'invalid_marker_to_top:{error}')
            return

        raw_alignment = local_z_alignment(raw_top_tuple[1])
        self.raw_platform_tilt_rad = math.acos(max(
            -1.0, min(1.0, raw_alignment)
        ))
        if raw_alignment < math.cos(self.maximum_platform_tilt_rad):
            self.clear_samples('platform_top_is_not_horizontal')
            return

        try:
            top_tuple = (
                level_upright_platform_pose(
                    pose_to_tuple(marker_base),
                    self.marker_to_top_xyz,
                    self.marker_to_top_quaternion,
                )
                if self.level_platform_from_upright_side_marker
                else raw_top_tuple
            )
        except ValueError as error:
            self.clear_samples(f'platform_leveling_failed:{error}')
            return

        xyz, quaternion = top_tuple
        if not all(
            lower <= value <= upper
            for value, lower, upper in zip(
                xyz, self.workspace_min, self.workspace_max
            )
        ):
            self.clear_samples('platform_top_outside_workspace')
            return
        if self.last_raw_tuple is not None:
            translation_jump = math.sqrt(sum(
                (left - right) ** 2
                for left, right in zip(xyz, self.last_raw_tuple[0])
            ))
            rotation_jump = angular_distance(
                quaternion_to_yaw(quaternion),
                quaternion_to_yaw(self.last_raw_tuple[1]),
            )
            if translation_jump > self.max_translation_jump_m:
                self.clear_samples('translation_jump')
            elif rotation_jump > self.max_rotation_jump_rad:
                self.clear_samples('rotation_jump')

        self.last_raw_tuple = top_tuple
        self.samples.append(top_tuple)
        self.accepted_pose_count += 1
        self.last_message_monotonic = time.monotonic()
        raw = PoseStamped()
        raw.header.stamp = message.header.stamp
        raw.header.frame_id = self.target_frame
        raw.pose = tuple_to_pose(*top_tuple)
        self.raw_publisher.publish(raw)

        if len(self.samples) < self.stable_sample_count:
            self.last_status = (
                f'collecting:{len(self.samples)}/{self.stable_sample_count}'
            )
            return
        mean_xyz, mean_quaternion, position_std, yaw_std = average_pose(
            self.samples
        )
        self.position_std = position_std
        self.yaw_std = yaw_std
        if (
            position_std > self.max_position_std_m
            or yaw_std > self.max_yaw_std_rad
        ):
            self.last_status = 'unstable_platform_pose'
            return

        stable = PoseStamped()
        stable.header.stamp = message.header.stamp
        stable.header.frame_id = self.target_frame
        stable.pose = tuple_to_pose(mean_xyz, mean_quaternion)
        self.pose_publisher.publish(stable)
        self.last_status = 'stable_platform_top'
        self.active = False
        self.get_logger().info(
            'Stable platform top from unique marker 582: '
            f'({mean_xyz[0]:.4f}, {mean_xyz[1]:.4f}, {mean_xyz[2]:.4f})'
        )

    def publish_status(self):
        age = (
            None
            if self.last_message_monotonic is None
            else time.monotonic() - self.last_message_monotonic
        )
        valid = self.last_status == 'stable_platform_top'
        payload = {
            'interface_version': 'aruco_platform_pose/v1',
            'state': self.last_status,
            'active': self.active,
            'valid': valid,
            'marker_id': self.marker_id,
            'matching_marker_count': self.matching_count,
            'marker_count_fresh': self.marker_count_fresh(),
            'marker_to_top_configured': self.marker_to_top_configured,
            'level_platform_from_upright_side_marker': (
                self.level_platform_from_upright_side_marker
            ),
            'raw_platform_tilt_rad': self.raw_platform_tilt_rad,
            'latest_tf_fallback_count': self.latest_tf_fallback_count,
            'target_frame': self.target_frame,
            'sample_count': len(self.samples),
            'stable_sample_count': self.stable_sample_count,
            'position_std_m': (
                None if not math.isfinite(self.position_std)
                else self.position_std
            ),
            'yaw_std_rad': (
                None if not math.isfinite(self.yaw_std) else self.yaw_std
            ),
            'input_age_seconds': age,
            'filter_reset_count': self.filter_reset_count,
            'reset_reason_counts': dict(sorted(
                self.reset_reason_counts.items()
            )),
            'pose_callback_count': self.pose_callback_count,
            'accepted_pose_count': self.accepted_pose_count,
            'last_pose_age_seconds': self.last_pose_age_seconds,
            'maximum_pose_age_observed_seconds': (
                self.maximum_pose_age_observed_seconds
            ),
            'image_check_period_seconds': self.image_check_period_seconds,
        }
        message = String()
        message.data = json.dumps(payload, separators=(',', ':'))
        self.status_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoPlatformPoseNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
