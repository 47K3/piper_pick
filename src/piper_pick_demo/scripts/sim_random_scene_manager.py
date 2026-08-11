#!/usr/bin/env python3
"""Reconcile the randomized Gazebo pickup scene before observation starts."""

import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import DeleteEntity
from gazebo_msgs.srv import GetModelList
from gazebo_msgs.srv import SpawnEntity
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


class SimRandomSceneManager(Node):
    """Replace stale entities and expose randomized-scene readiness."""

    def __init__(self):
        super().__init__('sim_random_scene_manager')
        self.declare_parameter('bag_model_path', '')
        self.declare_parameter('platform_model_path', '')
        self.declare_parameter('bag_name', 'takeaway_bag')
        self.declare_parameter(
            'platform_name', 'takeaway_pickup_platform'
        )
        self.declare_parameter('bag_pose', [0.47, 0.0, 0.44, 0.0])
        self.declare_parameter('platform_pose', [0.60, 0.0, 0.0, 0.0])
        self.declare_parameter('service_timeout_seconds', 12.0)
        self.declare_parameter('retry_delay_seconds', 1.0)
        self.declare_parameter('poll_interval_seconds', 0.20)
        self.declare_parameter('model_states_max_age_seconds', 1.0)
        self.declare_parameter('delete_absence_samples', 5)
        self.declare_parameter('delete_quiet_seconds', 1.0)
        self.declare_parameter('platform_settle_seconds', 0.75)
        self.declare_parameter('pose_stable_samples', 5)
        self.declare_parameter('bag_settle_timeout_seconds', 10.0)
        self.declare_parameter('bag_spawn_clearance', 0.03)
        self.declare_parameter('platform_pose_tolerance', 0.005)
        self.declare_parameter('bag_xy_tolerance', 0.025)
        self.declare_parameter('bag_ground_z_tolerance', 0.015)
        self.declare_parameter('bag_yaw_tolerance', 0.20)
        self.declare_parameter('linear_velocity_tolerance', 0.02)
        self.declare_parameter('angular_velocity_tolerance', 0.10)
        self.declare_parameter('arm_park_timeout_seconds', 90.0)
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter(
            'ready_service', '/piper_wide_scene/ready'
        )
        self.declare_parameter(
            'status_topic', '/piper_wide_scene/status'
        )
        self.declare_parameter(
            'arm_parked_service', '/piper_wide_scene/arm_parked'
        )

        self.bag_model_path = self._existing_file('bag_model_path')
        self.platform_model_path = self._existing_file(
            'platform_model_path'
        )
        self.bag_name = self._string('bag_name')
        self.platform_name = self._string('platform_name')
        self.bag_pose = self._pose('bag_pose')
        self.platform_pose = self._pose('platform_pose')
        self.service_timeout = self._positive('service_timeout_seconds')
        self.retry_delay = self._positive('retry_delay_seconds')
        self.poll_interval = self._positive('poll_interval_seconds')
        self.model_states_max_age = self._positive(
            'model_states_max_age_seconds'
        )
        self.delete_absence_samples = self._positive_integer(
            'delete_absence_samples'
        )
        self.delete_quiet = self._nonnegative('delete_quiet_seconds')
        self.platform_settle = self._nonnegative(
            'platform_settle_seconds'
        )
        self.pose_stable_samples = self._positive_integer(
            'pose_stable_samples'
        )
        self.bag_settle_timeout = self._positive(
            'bag_settle_timeout_seconds'
        )
        self.bag_spawn_clearance = self._positive(
            'bag_spawn_clearance'
        )
        self.platform_pose_tolerance = self._positive(
            'platform_pose_tolerance'
        )
        self.bag_xy_tolerance = self._positive('bag_xy_tolerance')
        self.bag_ground_z_tolerance = self._positive(
            'bag_ground_z_tolerance'
        )
        self.bag_yaw_tolerance = self._positive('bag_yaw_tolerance')
        self.linear_velocity_tolerance = self._positive(
            'linear_velocity_tolerance'
        )
        self.angular_velocity_tolerance = self._positive(
            'angular_velocity_tolerance'
        )
        self.arm_park_timeout = self._positive(
            'arm_park_timeout_seconds'
        )
        self.max_attempts = self._positive_integer('max_attempts')

        self.delete_client = self.create_client(
            DeleteEntity, '/delete_entity'
        )
        self.spawn_client = self.create_client(
            SpawnEntity, '/spawn_entity'
        )
        self.model_list_client = self.create_client(
            GetModelList, '/get_model_list'
        )
        self.latest_model_states = {}
        self.latest_model_states_time = None
        self.create_subscription(
            ModelStates,
            '/model_states',
            self._on_model_states,
            10,
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_publisher = self.create_publisher(
            String, self._string('status_topic'), latched
        )
        self.ready = False
        self.arm_parked = False
        self.detail = 'scene setup has not completed'
        self.scene_id = f'{time.time_ns():x}'
        self.measured_scene = {}
        self.create_service(
            Trigger,
            self._string('ready_service'),
            self._on_ready,
        )
        self.create_service(
            Trigger,
            self._string('arm_parked_service'),
            self._on_arm_parked,
        )

    def _string(self, name):
        value = self.get_parameter(name).value
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{name} must be a non-empty string.')
        return value.strip()

    def _existing_file(self, name):
        path = Path(self._string(name))
        if not path.is_file():
            raise ValueError(f'{name} does not exist: {path}')
        return path

    def _positive(self, name):
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be finite and positive.')
        return value

    def _nonnegative(self, name):
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f'{name} must be finite and non-negative.')
        return value

    def _positive_integer(self, name):
        value = int(self.get_parameter(name).value)
        if value <= 0:
            raise ValueError(f'{name} must be positive.')
        return value

    def _pose(self, name):
        values = tuple(float(v) for v in self.get_parameter(name).value)
        if len(values) != 4 or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{name} must contain finite x/y/z/yaw values.')
        return values

    def _on_ready(self, _request, response):
        response.success = self.ready
        response.message = self.detail
        return response

    def _on_arm_parked(self, _request, response):
        self.arm_parked = True
        response.success = True
        response.message = (
            'safe_park completion acknowledged; scene setup may continue'
        )
        self.get_logger().info(
            'WIDE_GO2_SCENE ARM_PARKED: safe_park handshake received'
        )
        return response

    def _on_model_states(self, message):
        self.latest_model_states = {
            name: SimpleNamespace(pose=pose, twist=twist)
            for name, pose, twist in zip(
                message.name,
                message.pose,
                message.twist,
            )
        }
        self.latest_model_states_time = time.monotonic()

    def _publish_status(self, state, detail):
        self.detail = detail
        message = String()
        message.data = json.dumps({
            'state': state,
            'detail': detail,
            'scene_id': self.scene_id,
            'bag_name': self.bag_name,
            'platform_name': self.platform_name,
            'desired_bag_pose': self.bag_pose,
            'desired_platform_pose': self.platform_pose,
            'measured_scene': self.measured_scene,
        }, separators=(',', ':'))
        self.status_publisher.publish(message)
        self.get_logger().info(f'WIDE_GO2_SCENE {state}: {detail}')

    def _wait_for_services(self):
        clients = (
            ('/delete_entity', self.delete_client),
            ('/spawn_entity', self.spawn_client),
            ('/get_model_list', self.model_list_client),
        )
        for service_name, client in clients:
            if not client.wait_for_service(timeout_sec=self.service_timeout):
                raise RuntimeError(f'{service_name} is unavailable.')
        deadline = time.monotonic() + self.service_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=self.poll_interval)
            if self._model_states_are_fresh():
                return
        raise RuntimeError('/model_states is unavailable or stale.')

    def _wait_for_arm_parked(self):
        self._publish_status(
            'WAITING_FOR_SAFE_PARK',
            'stale bag cleared; waiting for the arm to leave the spawn zone',
        )
        deadline = time.monotonic() + self.arm_park_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=self.poll_interval)
            if self.arm_parked:
                return
        raise RuntimeError(
            'arm safe_park handshake timed out; refusing to rebuild the scene'
        )

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self.service_timeout
        )
        if not future.done():
            try:
                client.remove_pending_request(future)
            except (AttributeError, ValueError):
                pass
            return None
        return future.result()

    def _model_names(self):
        response = self._call(
            self.model_list_client, GetModelList.Request()
        )
        return None if response is None else set(response.model_names)

    def _model_states_are_fresh(self):
        return (
            self.latest_model_states_time is not None
            and time.monotonic() - self.latest_model_states_time
            <= self.model_states_max_age
        )

    def _query_model_state(self, name):
        if not self._model_states_are_fresh():
            return False, False, None
        state = self.latest_model_states.get(name)
        return True, state is not None, state

    @staticmethod
    def _yaw(pose):
        orientation = pose.orientation
        siny_cosp = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )
        cosy_cosp = 1.0 - 2.0 * (
            orientation.y * orientation.y
            + orientation.z * orientation.z
        )
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _angle_error(first, second):
        return abs(math.atan2(
            math.sin(first - second),
            math.cos(first - second),
        ))

    @staticmethod
    def _vector_norm(vector):
        return math.sqrt(
            vector.x * vector.x
            + vector.y * vector.y
            + vector.z * vector.z
        )

    @classmethod
    def _state_summary(cls, response):
        pose = response.pose
        return {
            'x': round(pose.position.x, 6),
            'y': round(pose.position.y, 6),
            'z': round(pose.position.z, 6),
            'yaw': round(cls._yaw(pose), 6),
            'linear_speed': round(
                cls._vector_norm(response.twist.linear), 6
            ),
            'angular_speed': round(
                cls._vector_norm(response.twist.angular), 6
            ),
        }

    def _wait_for_model_absence(self, name):
        deadline = time.monotonic() + self.service_timeout
        consecutive = 0
        while rclpy.ok() and time.monotonic() < deadline:
            names = self._model_names()
            state_answered, state_exists, _ = self._query_model_state(name)
            if (
                names is not None
                and name not in names
                and state_answered
                and not state_exists
            ):
                consecutive += 1
                if consecutive >= self.delete_absence_samples:
                    return True
            else:
                consecutive = 0
            time.sleep(self.poll_interval)
        return False

    def _pose_matches(
        self,
        response,
        expected_pose,
        xy_tolerance,
        z_tolerance,
        yaw_tolerance,
        require_still,
    ):
        x, y, z, yaw = expected_pose
        pose = response.pose
        matches = (
            abs(pose.position.x - x) <= xy_tolerance
            and abs(pose.position.y - y) <= xy_tolerance
            and abs(pose.position.z - z) <= z_tolerance
            and self._angle_error(self._yaw(pose), yaw) <= yaw_tolerance
        )
        if not matches or not require_still:
            return matches
        return (
            self._vector_norm(response.twist.linear)
            <= self.linear_velocity_tolerance
            and self._vector_norm(response.twist.angular)
            <= self.angular_velocity_tolerance
        )

    def _wait_for_valid_state(
        self,
        name,
        expected_pose,
        xy_tolerance,
        z_tolerance,
        yaw_tolerance,
        timeout,
        require_still,
    ):
        deadline = time.monotonic() + timeout
        consecutive = 0
        last_response = None
        while rclpy.ok() and time.monotonic() < deadline:
            names = self._model_names()
            state_answered, state_exists, response = (
                self._query_model_state(name)
            )
            valid = (
                names is not None
                and name in names
                and state_answered
                and state_exists
                and self._pose_matches(
                    response,
                    expected_pose,
                    xy_tolerance,
                    z_tolerance,
                    yaw_tolerance,
                    require_still,
                )
            )
            if state_exists:
                last_response = response
            if valid:
                consecutive += 1
                if consecutive >= self.pose_stable_samples:
                    return response
            else:
                consecutive = 0
            time.sleep(self.poll_interval)
        if last_response is not None:
            self.get_logger().warning(
                f'{name} last measured state: '
                f'{self._state_summary(last_response)}'
            )
        return None

    def _delete(self, name):
        for attempt in range(1, self.max_attempts + 1):
            request = DeleteEntity.Request()
            request.name = name
            response = self._call(self.delete_client, request)
            absent = self._wait_for_model_absence(name)
            if absent:
                self.get_logger().info(
                    f'Delete confirmed for {name} across '
                    f'{self.delete_absence_samples} consecutive samples.'
                )
                return
            status = 'service timed out'
            if response is not None:
                status = response.status_message
            self.get_logger().warning(
                f'Delete {name} attempt {attempt}/{self.max_attempts} '
                f'did not converge: {status}'
            )
            time.sleep(self.retry_delay)
        raise RuntimeError(f'could not remove stale entity {name}.')

    def _spawn(
        self,
        name,
        model_path,
        pose,
        xy_tolerance,
        z_tolerance,
        yaw_tolerance,
        require_still,
        timeout,
    ):
        model_xml = model_path.read_text(encoding='utf-8')
        x, y, z, yaw = pose
        for attempt in range(1, self.max_attempts + 1):
            request = SpawnEntity.Request()
            request.name = name
            request.xml = model_xml
            request.reference_frame = 'world'
            request.initial_pose.position.x = x
            request.initial_pose.position.y = y
            request.initial_pose.position.z = z
            request.initial_pose.orientation.z = math.sin(yaw / 2.0)
            request.initial_pose.orientation.w = math.cos(yaw / 2.0)
            response = self._call(self.spawn_client, request)
            state = self._wait_for_valid_state(
                name,
                pose,
                xy_tolerance,
                z_tolerance,
                yaw_tolerance,
                timeout,
                require_still,
            )
            if state is not None:
                return state
            status = 'service timed out'
            if response is not None:
                status = response.status_message
            self.get_logger().warning(
                f'Spawn {name} attempt {attempt}/{self.max_attempts} '
                f'did not converge: {status}'
            )
            # A failed validation may still have created a bad entity. Remove
            # it before retrying so a same-name SpawnEntity response cannot be
            # mistaken for the new generation.
            self._delete(name)
            time.sleep(self.delete_quiet)
            time.sleep(self.retry_delay)
        raise RuntimeError(f'could not spawn entity {name}.')

    def reconcile(self):
        self._publish_status(
            'SETTING_UP', 'clearing the stale randomized target'
        )
        self._wait_for_services()
        # Delete the bag first so perception cannot lock an old trial target.
        self._delete(self.bag_name)
        # A failed previous pick can leave the arm extended through the next
        # spawn volume.  Do not create a new platform or bag until the starter
        # has completed a controller-acknowledged safe_park trajectory.
        self._wait_for_arm_parked()
        self._delete(self.platform_name)
        # Gazebo removes model plugins and collision objects asynchronously.
        # Keep a quiet interval after both names have remained absent.
        time.sleep(self.delete_quiet)
        platform_state = self._spawn(
            self.platform_name,
            self.platform_model_path,
            self.platform_pose,
            self.platform_pose_tolerance,
            self.platform_pose_tolerance,
            0.03,
            True,
            self.service_timeout,
        )
        self.measured_scene['platform'] = self._state_summary(
            platform_state
        )
        # ModelState can precede collision registration by a physics update.
        time.sleep(self.platform_settle)
        bag_spawn_pose = list(self.bag_pose)
        bag_spawn_pose[2] += self.bag_spawn_clearance
        # Spawn above the top surface so the bag settles through contact
        # instead of starting with coincident collision boundaries.
        self._spawn(
            self.bag_name,
            self.bag_model_path,
            bag_spawn_pose,
            self.bag_xy_tolerance,
            self.bag_spawn_clearance + self.bag_ground_z_tolerance,
            self.bag_yaw_tolerance,
            False,
            self.service_timeout,
        )
        bag_state = self._wait_for_valid_state(
            self.bag_name,
            self.bag_pose,
            self.bag_xy_tolerance,
            self.bag_ground_z_tolerance,
            self.bag_yaw_tolerance,
            self.bag_settle_timeout,
            True,
        )
        if bag_state is None:
            raise RuntimeError(
                'takeaway bag did not settle on the requested platform '
                'pose; refusing to expose an invalid scene'
            )
        self.measured_scene['bag'] = self._state_summary(bag_state)
        self.ready = True
        measured = self.measured_scene['bag']
        self._publish_status(
            'READY',
            'scene generation verified; bag settled at '
            f"x={measured['x']:.4f}, y={measured['y']:.4f}, "
            f"z={measured['z']:.4f}; observation may start",
        )


def main(args=None):
    rclpy.init(args=args)
    node = SimRandomSceneManager()
    try:
        try:
            node.reconcile()
        except Exception as error:
            node.ready = False
            node._publish_status('ERROR', str(error))
            node.get_logger().fatal(f'WIDE_GO2_SCENE ERROR: {error}')
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
