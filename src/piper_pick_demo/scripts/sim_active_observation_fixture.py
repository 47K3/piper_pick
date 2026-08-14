#!/usr/bin/env python3
"""Prepare safe_park, spawn an off-centre marker, and start Gazebo scan."""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import sys
import time

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint


SCRIPT_DIRECTORY = Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))

from sim_aruco_marker_spawner import (  # noqa: E402
    marker_pose_from_camera_offset,
)
from sim_takeaway_bag_marker_spawner import (  # noqa: E402
    bag_marker_model_xml,
    compose_transform,
)


def randomized_camera_offset(
    random_seed,
    trial_index,
    x_bounds,
    y_bounds,
    distance_bounds,
):
    """Return a deterministic random optical-frame offset for one trial."""
    bounds = (x_bounds, y_bounds, distance_bounds)
    if trial_index < 0:
        raise ValueError('trial_index must be nonnegative.')
    for name, values in zip(('x', 'y', 'distance'), bounds):
        if (
            len(values) != 2
            or not all(math.isfinite(value) for value in values)
            or values[0] >= values[1]
        ):
            raise ValueError(f'{name} bounds must be finite and increasing.')
    if distance_bounds[0] <= 0.0:
        raise ValueError('distance bounds must be positive.')
    mixed_seed = (
        int(random_seed) * 6364136223846793005
        + (int(trial_index) + 1) * 1442695040888963407
    ) & ((1 << 64) - 1)
    generator = random.Random(mixed_seed)
    return tuple(
        generator.uniform(values[0], values[1]) for values in bounds
    )


class SimActiveObservationFixture(Node):
    """Create a repeatable off-centre target after positioning the arm."""

    def __init__(self):
        super().__init__('sim_active_observation_fixture')
        self.declare_parameter(
            'controller_action',
            '/arm_controller/follow_joint_trajectory',
        )
        self.declare_parameter(
            'observation_start_service',
            '/piper_active_observation/start',
        )
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter(
            'camera_frame', 'camera_color_optical_frame'
        )
        self.declare_parameter('model_name', 'active_observation_bag')
        self.declare_parameter(
            'safe_park_joints',
            [0.0, 0.10, -0.10, 0.0, 0.35, 0.0],
        )
        self.declare_parameter(
            'reference_joints',
            [0.0, 0.10, -0.10, 0.0, 0.0, 0.0],
        )
        self.declare_parameter('motion_duration_seconds', 3.0)
        self.declare_parameter('controller_goal_attempts', 3)
        self.declare_parameter(
            'controller_goal_response_timeout_seconds', 10.0
        )
        self.declare_parameter('marker_offset_x', 0.14)
        self.declare_parameter('marker_offset_y', 0.0)
        self.declare_parameter('marker_distance', 0.36)
        self.declare_parameter('randomize_marker_pose', False)
        self.declare_parameter('random_seed', 20260806)
        self.declare_parameter('random_trial_index', 0)
        self.declare_parameter(
            'random_marker_offset_x_range', [-0.18, 0.18]
        )
        self.declare_parameter(
            'random_marker_offset_y_range', [-0.05, 0.05]
        )
        self.declare_parameter(
            'random_marker_distance_range', [0.32, 0.42]
        )
        self.declare_parameter('marker_size', 0.05)
        self.declare_parameter('white_margin', 0.01)
        self.declare_parameter('wait_timeout_seconds', 60.0)
        self.declare_parameter(
            'marker_to_handle_xyz', [0.0, 0.09, -0.03]
        )
        self.declare_parameter(
            'marker_to_handle_quaternion', [0.0, 0.0, 0.0, 1.0]
        )
        self.declare_parameter(
            'marker_ground_truth_topic',
            '/active_observation_sim/marker_ground_truth',
        )
        self.declare_parameter(
            'handle_ground_truth_topic',
            '/active_observation_sim/handle_ground_truth',
        )
        self.declare_parameter(
            'fixture_status_topic',
            '/active_observation_sim/fixture_status',
        )

        self.controller_action = self._string('controller_action')
        self.observation_start_service = self._string(
            'observation_start_service'
        )
        self.world_frame = self._string('world_frame').lstrip('/')
        self.camera_frame = self._string('camera_frame').lstrip('/')
        self.model_name = self._string('model_name')
        self.safe_park_joints = self._vector('safe_park_joints', 6)
        self.reference_joints = self._vector('reference_joints', 6)
        self.motion_duration = self._positive('motion_duration_seconds')
        self.controller_goal_attempts = int(
            self.get_parameter('controller_goal_attempts').value
        )
        if not 1 <= self.controller_goal_attempts <= 5:
            raise ValueError('controller_goal_attempts must be in [1, 5].')
        self.controller_goal_response_timeout = self._positive(
            'controller_goal_response_timeout_seconds'
        )
        self.marker_offset_x = self._finite('marker_offset_x')
        self.marker_offset_y = self._finite('marker_offset_y')
        self.marker_distance = self._positive('marker_distance')
        self.randomize_marker_pose = self._boolean(
            'randomize_marker_pose'
        )
        self.random_seed = self._integer(
            'random_seed', 0, (1 << 31) - 1
        )
        self.random_trial_index = self._integer(
            'random_trial_index', 0, 1000000
        )
        self.random_marker_offset_x_range = self._vector(
            'random_marker_offset_x_range', 2
        )
        self.random_marker_offset_y_range = self._vector(
            'random_marker_offset_y_range', 2
        )
        self.random_marker_distance_range = self._vector(
            'random_marker_distance_range', 2
        )
        if self.randomize_marker_pose:
            (
                self.marker_offset_x,
                self.marker_offset_y,
                self.marker_distance,
            ) = randomized_camera_offset(
                self.random_seed,
                self.random_trial_index,
                self.random_marker_offset_x_range,
                self.random_marker_offset_y_range,
                self.random_marker_distance_range,
            )
        self.marker_size = self._positive('marker_size')
        self.white_margin = self._positive('white_margin')
        self.wait_timeout = self._positive('wait_timeout_seconds')
        self.marker_to_handle_xyz = self._vector(
            'marker_to_handle_xyz', 3
        )
        self.marker_to_handle_quaternion = self._vector(
            'marker_to_handle_quaternion', 4
        )

        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.controller_action,
        )
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.start_client = self.create_client(
            Trigger, self.observation_start_service
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_publisher = self.create_publisher(
            PoseStamped,
            self._string('marker_ground_truth_topic'),
            latched,
        )
        self.handle_publisher = self.create_publisher(
            PoseStamped,
            self._string('handle_ground_truth_topic'),
            latched,
        )
        self.fixture_status_publisher = self.create_publisher(
            String,
            self._string('fixture_status_topic'),
            latched,
        )
        self.marker_ground_truth = None
        self.handle_ground_truth = None
        self.create_timer(0.5, self.publish_ground_truth)
        self.publish_fixture_status('configured')

    def _string(self, name):
        value = self.get_parameter(name).value
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{name} must be a non-empty string.')
        return value.strip()

    def _finite(self, name):
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite.')
        return value

    def _positive(self, name):
        value = self._finite(name)
        if value <= 0.0:
            raise ValueError(f'{name} must be positive.')
        return value

    def _boolean(self, name):
        value = self.get_parameter(name).value
        if not isinstance(value, bool):
            raise ValueError(f'{name} must be a boolean.')
        return value

    def _integer(self, name, minimum, maximum):
        value = self.get_parameter(name).value
        if (
            isinstance(value, bool)
            or not isinstance(value, int)
            or value < minimum
            or value > maximum
        ):
            raise ValueError(
                f'{name} must be an integer in [{minimum}, {maximum}].'
            )
        return value

    def _vector(self, name, size):
        values = tuple(float(v) for v in self.get_parameter(name).value)
        if len(values) != size or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{name} must contain {size} finite values.')
        return values

    def wait_for_transform(self):
        deadline = time.monotonic() + self.wait_timeout
        last_error = 'transform not yet available'
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                return self.tf_buffer.lookup_transform(
                    self.world_frame,
                    self.camera_frame,
                    Time(),
                    timeout=Duration(seconds=0.1),
                )
            except TransformException as error:
                last_error = str(error)
        raise RuntimeError(f'Camera transform unavailable: {last_error}')

    def move_arm(self, joints, label):
        if not self.trajectory_client.wait_for_server(
            timeout_sec=self.wait_timeout
        ):
            raise RuntimeError(f'{self.controller_action} is unavailable.')
        last_error = 'no controller response'
        for attempt in range(1, self.controller_goal_attempts + 1):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = [
                f'joint{index}' for index in range(1, 7)
            ]
            point = JointTrajectoryPoint()
            point.positions = list(joints)
            point.time_from_start = Duration(
                seconds=self.motion_duration
            ).to_msg()
            goal.trajectory.points = [point]
            send_future = self.trajectory_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(
                self,
                send_future,
                timeout_sec=self.controller_goal_response_timeout,
            )
            goal_handle = (
                send_future.result() if send_future.done() else None
            )
            if goal_handle is None:
                last_error = 'goal response timed out'
                self.get_logger().warning(
                    f'{label} attempt {attempt}/'
                    f'{self.controller_goal_attempts}: {last_error}; '
                    'waiting for any accepted motion to finish before retry.'
                )
                deadline = (
                    time.monotonic() + self.motion_duration + 1.0
                )
                while rclpy.ok() and time.monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.1)
                continue
            if not goal_handle.accepted:
                last_error = 'goal rejected'
                self.get_logger().warning(
                    f'{label} attempt {attempt}/'
                    f'{self.controller_goal_attempts}: {last_error}.'
                )
                continue

            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(
                self, result_future, timeout_sec=self.wait_timeout
            )
            wrapped = (
                result_future.result() if result_future.done() else None
            )
            if wrapped is not None and wrapped.result.error_code == 0:
                self.get_logger().info(f'SIM_FIXTURE reached {label}.')
                return
            code = None if wrapped is None else wrapped.result.error_code
            last_error = f'trajectory result {code}'
            self.get_logger().warning(
                f'{label} attempt {attempt}/'
                f'{self.controller_goal_attempts}: {last_error}.'
            )
        raise RuntimeError(
            f'{label} trajectory failed after '
            f'{self.controller_goal_attempts} attempts: {last_error}'
        )

    def spawn_marker(self):
        if not self.spawn_client.wait_for_service(
            timeout_sec=self.wait_timeout
        ):
            raise RuntimeError('/spawn_entity is unavailable.')
        transform = self.wait_for_transform().transform
        camera_position = (
            transform.translation.x,
            transform.translation.y,
            transform.translation.z,
        )
        camera_quaternion = (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        )
        marker_position, marker_quaternion = marker_pose_from_camera_offset(
            camera_position,
            camera_quaternion,
            (
                self.marker_offset_x,
                self.marker_offset_y,
                self.marker_distance,
            ),
        )
        handle_position, handle_quaternion = compose_transform(
            marker_position,
            marker_quaternion,
            self.marker_to_handle_xyz,
            self.marker_to_handle_quaternion,
        )

        demo_share = Path(get_package_share_directory('piper_pick_demo'))
        aruco_share = Path(get_package_share_directory('aruco_ros'))
        request = SpawnEntity.Request()
        request.name = self.model_name
        request.robot_namespace = '/active_observation_sim'
        request.reference_frame = self.world_frame
        request.xml = bag_marker_model_xml(
            self.marker_size + 2.0 * self.white_margin,
            (
                demo_share
                / 'models/aruco_marker_582/materials/scripts'
            ).as_uri(),
            (aruco_share / 'etc').as_uri(),
            self.marker_to_handle_xyz,
        )
        request.initial_pose.position.x = marker_position[0]
        request.initial_pose.position.y = marker_position[1]
        request.initial_pose.position.z = marker_position[2]
        request.initial_pose.orientation.x = marker_quaternion[0]
        request.initial_pose.orientation.y = marker_quaternion[1]
        request.initial_pose.orientation.z = marker_quaternion[2]
        request.initial_pose.orientation.w = marker_quaternion[3]
        future = self.spawn_client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self.wait_timeout
        )
        result = future.result() if future.done() else None
        if result is None or not result.success:
            detail = 'timeout' if result is None else result.status_message
            raise RuntimeError(f'Failed to spawn marker fixture: {detail}')

        self.marker_ground_truth = PoseStamped()
        self.marker_ground_truth.header.frame_id = self.world_frame
        self.marker_ground_truth.pose = request.initial_pose
        self.handle_ground_truth = PoseStamped()
        self.handle_ground_truth.header.frame_id = self.world_frame
        self.handle_ground_truth.pose.position.x = handle_position[0]
        self.handle_ground_truth.pose.position.y = handle_position[1]
        self.handle_ground_truth.pose.position.z = handle_position[2]
        self.handle_ground_truth.pose.orientation.x = handle_quaternion[0]
        self.handle_ground_truth.pose.orientation.y = handle_quaternion[1]
        self.handle_ground_truth.pose.orientation.z = handle_quaternion[2]
        self.handle_ground_truth.pose.orientation.w = handle_quaternion[3]
        self.publish_ground_truth()
        self.publish_fixture_status('spawned')
        self.get_logger().info(
            'SIM_FIXTURE spawned marker at optical offset '
            f'({self.marker_offset_x:.3f}, {self.marker_offset_y:.3f}, '
            f'{self.marker_distance:.3f}) m; random='
            f'{str(self.randomize_marker_pose).lower()} seed='
            f'{self.random_seed} trial={self.random_trial_index}.'
        )

    def start_observation(self):
        if not self.start_client.wait_for_service(
            timeout_sec=self.wait_timeout
        ):
            raise RuntimeError(
                f'{self.observation_start_service} unavailable.'
            )
        future = self.start_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self.wait_timeout
        )
        result = future.result() if future.done() else None
        if result is None or not result.success:
            detail = 'timeout' if result is None else result.message
            raise RuntimeError(f'Observation start failed: {detail}')
        self.publish_fixture_status('observation_started')
        self.get_logger().info('SIM_FIXTURE active observation started.')

    def run(self):
        self.move_arm(self.reference_joints, 'marker_reference')
        self.spawn_marker()
        self.move_arm(self.safe_park_joints, 'safe_park')
        self.start_observation()

    def publish_ground_truth(self):
        if self.marker_ground_truth is None:
            return
        stamp = self.get_clock().now().to_msg()
        self.marker_ground_truth.header.stamp = stamp
        self.handle_ground_truth.header.stamp = stamp
        self.marker_publisher.publish(self.marker_ground_truth)
        self.handle_publisher.publish(self.handle_ground_truth)

    def publish_fixture_status(self, state):
        payload = {
            'interface_version': 'active_observation_fixture/v1',
            'state': state,
            'randomization_enabled': self.randomize_marker_pose,
            'random_seed': self.random_seed,
            'random_trial_index': self.random_trial_index,
            'marker_offset_camera_m': [
                round(self.marker_offset_x, 6),
                round(self.marker_offset_y, 6),
                round(self.marker_distance, 6),
            ],
        }
        if self.marker_ground_truth is not None:
            payload['marker_world_xyz_m'] = [
                round(self.marker_ground_truth.pose.position.x, 6),
                round(self.marker_ground_truth.pose.position.y, 6),
                round(self.marker_ground_truth.pose.position.z, 6),
            ]
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.fixture_status_publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = SimActiveObservationFixture()
    try:
        node.run()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        node.get_logger().fatal(str(error))
        raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
