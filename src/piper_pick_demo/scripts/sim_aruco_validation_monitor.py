#!/usr/bin/env python3
"""Combine simulated marker accuracy and MoveIt plan/execute status."""

import json
import math

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


def position_error(left, right):
    """Return Euclidean position error between two Pose messages."""
    return math.sqrt(
        (left.position.x - right.position.x) ** 2
        + (left.position.y - right.position.y) ** 2
        + (left.position.z - right.position.z) ** 2
    )


def quaternion_angle(left, right):
    """Return the shortest unsigned quaternion rotation angle."""
    left_values = (
        left.orientation.x,
        left.orientation.y,
        left.orientation.z,
        left.orientation.w,
    )
    right_values = (
        right.orientation.x,
        right.orientation.y,
        right.orientation.z,
        right.orientation.w,
    )
    left_norm = math.sqrt(sum(value * value for value in left_values))
    right_norm = math.sqrt(sum(value * value for value in right_values))
    if left_norm < 1.0e-9 or right_norm < 1.0e-9:
        return math.inf
    dot = sum(
        left_value * right_value
        for left_value, right_value in zip(left_values, right_values)
    ) / (left_norm * right_norm)
    return 2.0 * math.acos(min(1.0, max(0.0, abs(dot))))


class SimArucoValidationMonitor(Node):
    """Publish one machine-readable result for the complete simulation."""

    def __init__(self):
        super().__init__('sim_aruco_validation_monitor')
        self.declare_parameter(
            'ground_truth_topic', '/aruco_plan_sim/marker_ground_truth'
        )
        self.declare_parameter(
            'detected_pose_topic', '/takeaway_perception/bag_pose'
        )
        self.declare_parameter(
            'plan_status_topic', '/aruco_plan_validation/status'
        )
        self.declare_parameter('result_topic', '/aruco_plan_sim/result')
        self.declare_parameter('expected_frame', 'base_link')
        self.declare_parameter('max_position_error_m', 0.03)
        self.declare_parameter('tf_timeout_seconds', 0.25)
        self.declare_parameter('expect_motion_execution', False)
        self.declare_parameter('require_active_observation', False)
        self.declare_parameter(
            'observation_status_topic',
            '/piper_active_observation/status',
        )
        self.declare_parameter(
            'fixture_status_topic',
            '/active_observation_sim/fixture_status',
        )

        self.ground_truth_topic = self._string('ground_truth_topic')
        self.detected_pose_topic = self._string('detected_pose_topic')
        self.plan_status_topic = self._string('plan_status_topic')
        self.result_topic = self._string('result_topic')
        self.expected_frame = self._string('expected_frame').lstrip('/')
        self.max_position_error = self._positive('max_position_error_m')
        self.tf_timeout = self._positive('tf_timeout_seconds')
        self.expect_motion_execution = self._boolean(
            'expect_motion_execution'
        )
        self.require_active_observation = self._boolean(
            'require_active_observation'
        )

        self.ground_truth = None
        self.detected = None
        self.plan_status = None
        self.observation_status = None
        self.fixture_status = None
        self.last_pass = False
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
        self.create_subscription(
            PoseStamped,
            self.ground_truth_topic,
            self.on_ground_truth,
            latched,
        )
        self.create_subscription(
            PoseStamped,
            self.detected_pose_topic,
            self.on_detected,
            reliable,
        )
        self.create_subscription(
            String,
            self.plan_status_topic,
            self.on_plan_status,
            latched,
        )
        if self.require_active_observation:
            self.create_subscription(
                String,
                self._string('observation_status_topic'),
                self.on_observation_status,
                latched,
            )
        self.create_subscription(
            String,
            self._string('fixture_status_topic'),
            self.on_fixture_status,
            latched,
        )
        self.publisher = self.create_publisher(
            String, self.result_topic, latched
        )
        self.create_timer(0.25, self.publish_result)

    def _string(self, name):
        value = self.get_parameter(name).value
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{name} must be a non-empty string.')
        return value.strip()

    def _positive(self, name):
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be finite and positive.')
        return value

    def _boolean(self, name):
        value = self.get_parameter(name).value
        if not isinstance(value, bool):
            raise ValueError(f'{name} must be a boolean.')
        return value

    def on_ground_truth(self, message):
        self.ground_truth = message

    def on_detected(self, message):
        self.detected = message

    def on_plan_status(self, message):
        try:
            self.plan_status = json.loads(message.data)
        except json.JSONDecodeError:
            self.plan_status = {
                'success': False,
                'state': 'invalid_plan_status_json',
            }

    def on_observation_status(self, message):
        try:
            self.observation_status = json.loads(message.data)
        except json.JSONDecodeError:
            self.observation_status = {
                'state': 'invalid_observation_status_json',
            }

    def on_fixture_status(self, message):
        try:
            self.fixture_status = json.loads(message.data)
        except json.JSONDecodeError:
            self.fixture_status = {
                'state': 'invalid_fixture_status_json',
            }

    def transformed_ground_truth(self):
        if self.ground_truth is None:
            return None
        source_frame = self.ground_truth.header.frame_id.lstrip('/')
        if source_frame == self.expected_frame:
            return self.ground_truth.pose
        try:
            transform = self.tf_buffer.lookup_transform(
                self.expected_frame,
                source_frame,
                Time(),
                timeout=Duration(seconds=self.tf_timeout),
            )
            return do_transform_pose(self.ground_truth.pose, transform)
        except TransformException:
            return None

    def publish_result(self):
        truth = self.transformed_ground_truth()
        error = None
        angle_error = None
        if truth is not None and self.detected is not None:
            error = position_error(truth, self.detected.pose)
            angle_error = quaternion_angle(truth, self.detected.pose)
        perception_success = (
            error is not None and error <= self.max_position_error
        )
        plan_success = bool(
            self.plan_status is not None
            and self.plan_status.get('success', False)
        )
        motion_executed = bool(
            self.plan_status is not None
            and self.plan_status.get('motion_executed', False)
        )
        execution_state_matches = (
            motion_executed == self.expect_motion_execution
        )
        observation_success = (
            not self.require_active_observation
            or bool(
                self.observation_status is not None
                and self.observation_status.get('state') == 'FOUND'
                and self.observation_status.get(
                    'stable_target_seen', False
                )
            )
        )
        passed = (
            perception_success
            and plan_success
            and execution_state_matches
            and observation_success
        )
        if error is None:
            state = 'waiting_for_perception_comparison'
        elif not perception_success:
            state = 'perception_error_too_large'
        elif self.plan_status is None:
            state = 'waiting_for_plan'
        elif not plan_success:
            state = self.plan_status.get('state', 'plan_failed')
        elif not execution_state_matches:
            state = 'motion_execution_state_mismatch'
        elif not observation_success:
            state = 'waiting_for_active_observation'
        else:
            state = 'validation_passed'
        payload = {
            'interface_version': 'aruco_plan_sim/v2',
            'success': passed,
            'state': state,
            'perception_success': perception_success,
            'plan_success': plan_success,
            'motion_executed': motion_executed,
            'expected_motion_executed': self.expect_motion_execution,
            'active_observation_required': (
                self.require_active_observation
            ),
            'active_observation_success': observation_success,
            'observation_state': (
                None if self.observation_status is None
                else self.observation_status.get('state')
            ),
            'raw_marker_fresh': bool(
                self.observation_status is not None
                and self.observation_status.get('raw_marker_fresh', False)
            ),
            'position_error_m': (
                None if error is None else round(error, 6)
            ),
            'orientation_error_rad': (
                None if angle_error is None else round(angle_error, 6)
            ),
            'max_position_error_m': self.max_position_error,
            'fixture_randomized': bool(
                self.fixture_status is not None
                and self.fixture_status.get('randomization_enabled', False)
            ),
            'random_seed': (
                None if self.fixture_status is None
                else self.fixture_status.get('random_seed')
            ),
            'random_trial_index': (
                None if self.fixture_status is None
                else self.fixture_status.get('random_trial_index')
            ),
            'marker_offset_camera_m': (
                None if self.fixture_status is None
                else self.fixture_status.get('marker_offset_camera_m')
            ),
        }
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.publisher.publish(message)
        if passed and not self.last_pass:
            self.get_logger().info(
                'ARUCO_SIM_VALIDATION_PASS '
                f'position_error={error:.6f}m plan_success=true '
                f'motion_executed={str(motion_executed).lower()}'
            )
        self.last_pass = passed


def main(args=None):
    rclpy.init(args=args)
    node = SimArucoValidationMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        # A launch-wide SIGINT can invalidate the executor context while
        # rclpy is unwinding.  Only suppress that normal shutdown race.
        if rclpy.ok():
            raise
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
