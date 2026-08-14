#!/usr/bin/env python3
"""Move the simulated Piper to safe_park and start active observation."""

import math
import time

from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


class SimActiveObservationStarter(Node):
    """Provide the supervised start sequence used by the Go2 experiment."""

    def __init__(self):
        super().__init__('sim_active_observation_starter')
        self.declare_parameter(
            'controller_action',
            '/arm_controller/follow_joint_trajectory',
        )
        self.declare_parameter(
            'observation_start_service',
            '/piper_active_observation/start',
        )
        self.declare_parameter('scene_ready_service', '')
        self.declare_parameter('scene_arm_parked_service', '')
        self.declare_parameter(
            'safe_park_joints',
            [0.0, 0.10, -0.10, 0.0, 0.35, 0.0],
        )
        self.declare_parameter('motion_duration_seconds', 3.0)
        self.declare_parameter('wait_timeout_seconds', 45.0)
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('safe_park_tolerance', 0.03)
        self.declare_parameter('safe_park_stable_samples', 5)
        self.declare_parameter('joint_states_max_age_seconds', 1.0)
        self.declare_parameter('action_response_timeout_seconds', 5.0)
        self.declare_parameter(
            'safe_park_verification_timeout_seconds', 15.0
        )

        self.controller_action = self._string('controller_action')
        self.observation_start_service = self._string(
            'observation_start_service'
        )
        self.scene_ready_service = self._optional_string(
            'scene_ready_service'
        )
        self.scene_arm_parked_service = self._optional_string(
            'scene_arm_parked_service'
        )
        self.safe_park_joints = self._vector('safe_park_joints', 6)
        self.motion_duration = self._positive('motion_duration_seconds')
        self.wait_timeout = self._positive('wait_timeout_seconds')
        self.safe_park_tolerance = self._positive(
            'safe_park_tolerance'
        )
        self.safe_park_stable_samples = self._positive_integer(
            'safe_park_stable_samples'
        )
        self.joint_states_max_age = self._positive(
            'joint_states_max_age_seconds'
        )
        self.action_response_timeout = self._positive(
            'action_response_timeout_seconds'
        )
        self.safe_park_verification_timeout = self._positive(
            'safe_park_verification_timeout_seconds'
        )
        self.latest_joint_positions = {}
        self.latest_joint_state_time = None
        self.create_subscription(
            JointState,
            self._string('joint_states_topic'),
            self._on_joint_state,
            20,
        )
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.controller_action,
        )
        self.start_client = self.create_client(
            Trigger,
            self.observation_start_service,
        )
        self.scene_ready_client = None
        if self.scene_ready_service:
            self.scene_ready_client = self.create_client(
                Trigger, self.scene_ready_service
            )
        self.scene_arm_parked_client = None
        if self.scene_arm_parked_service:
            self.scene_arm_parked_client = self.create_client(
                Trigger, self.scene_arm_parked_service
            )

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

    def _positive_integer(self, name):
        value = int(self.get_parameter(name).value)
        if value <= 0:
            raise ValueError(f'{name} must be positive.')
        return value

    def _optional_string(self, name):
        value = self.get_parameter(name).value
        if not isinstance(value, str):
            raise ValueError(f'{name} must be a string.')
        return value.strip()

    def _vector(self, name, size):
        values = tuple(float(v) for v in self.get_parameter(name).value)
        if len(values) != size or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{name} must contain {size} finite values.')
        return values

    def _on_joint_state(self, message):
        self.latest_joint_positions = {
            name: position
            for name, position in zip(message.name, message.position)
        }
        self.latest_joint_state_time = time.monotonic()

    def _safe_park_error(self):
        if (
            self.latest_joint_state_time is None
            or time.monotonic() - self.latest_joint_state_time
            > self.joint_states_max_age
        ):
            return None
        errors = []
        for index, target in enumerate(self.safe_park_joints, start=1):
            actual = self.latest_joint_positions.get(f'joint{index}')
            if actual is None or not math.isfinite(actual):
                return None
            errors.append(abs(actual - target))
        return max(errors)

    def _wait_for_measured_safe_park(self, timeout):
        deadline = time.monotonic() + timeout
        consecutive = 0
        last_error = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.10)
            error = self._safe_park_error()
            if error is not None:
                last_error = error
            if error is not None and error <= self.safe_park_tolerance:
                consecutive += 1
                if consecutive >= self.safe_park_stable_samples:
                    self.get_logger().info(
                        'WIDE_GO2_STARTER measured safe_park stable for '
                        f'{consecutive} samples; max joint error={error:.5f} rad.'
                    )
                    return True
            else:
                consecutive = 0
        detail = (
            'joint state unavailable'
            if last_error is None
            else f'max joint error={last_error:.5f} rad'
        )
        self.get_logger().error(
            'WIDE_GO2_STARTER safe_park measurement timed out: '
            f'{detail}.'
        )
        return False

    def wait_for_scene(self):
        if self.scene_ready_client is None:
            return
        deadline = time.monotonic() + self.wait_timeout
        last_message = 'scene manager has not reported readiness'
        while rclpy.ok() and time.monotonic() < deadline:
            if not self.scene_ready_client.wait_for_service(timeout_sec=0.25):
                continue
            future = self.scene_ready_client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=1.0
            )
            response = future.result() if future.done() else None
            if response is not None and response.success:
                self.get_logger().info(
                    f'WIDE_GO2_STARTER scene ready: {response.message}'
                )
                return
            if response is not None:
                last_message = response.message
            else:
                try:
                    self.scene_ready_client.remove_pending_request(future)
                except (AttributeError, ValueError):
                    pass
            time.sleep(0.25)
        raise RuntimeError(
            f'{self.scene_ready_service} did not become ready: '
            f'{last_message}'
        )

    def move_to_safe_park(self):
        if not self.trajectory_client.wait_for_server(
            timeout_sec=self.wait_timeout
        ):
            raise RuntimeError(f'{self.controller_action} is unavailable.')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [
            f'joint{index}' for index in range(1, 7)
        ]
        point = JointTrajectoryPoint()
        point.positions = list(self.safe_park_joints)
        point.time_from_start = Duration(
            seconds=self.motion_duration
        ).to_msg()
        goal.trajectory.points = [point]

        send_future = self.trajectory_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=self.action_response_timeout,
        )
        goal_handle = send_future.result() if send_future.done() else None
        if goal_handle is None:
            self.get_logger().warning(
                'safe_park action response timed out; verifying the actual '
                'joint positions because the controller may have accepted '
                'the goal despite a lost DDS response.'
            )
            if self._wait_for_measured_safe_park(
                self.safe_park_verification_timeout
            ):
                self.get_logger().info(
                    'WIDE_GO2_STARTER reached safe_park by joint-state '
                    'fallback; arm is ready to search.'
                )
                return
            raise RuntimeError(
                'safe_park action response and measured convergence both '
                'timed out.'
            )
        if not goal_handle.accepted:
            raise RuntimeError('safe_park controller goal was not accepted.')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=(
                self.motion_duration + self.action_response_timeout
            ),
        )
        wrapped = result_future.result() if result_future.done() else None
        action_succeeded = (
            wrapped is not None and wrapped.result.error_code == 0
        )
        if not action_succeeded:
            code = None if wrapped is None else wrapped.result.error_code
            self.get_logger().warning(
                f'safe_park action result was not successful ({code}); '
                'checking measured joint convergence.'
            )
        if not self._wait_for_measured_safe_park(
            self.safe_park_verification_timeout
        ):
            raise RuntimeError(
                'safe_park did not converge in measured joint states.'
            )
        self.get_logger().info(
            'WIDE_GO2_STARTER reached safe_park; arm is ready to search.'
        )

    def notify_scene_arm_parked(self):
        if self.scene_arm_parked_client is None:
            return
        if not self.scene_arm_parked_client.wait_for_service(
            timeout_sec=self.wait_timeout
        ):
            raise RuntimeError(
                f'{self.scene_arm_parked_service} is unavailable.'
            )
        future = self.scene_arm_parked_client.call_async(
            Trigger.Request()
        )
        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=self.wait_timeout,
        )
        response = future.result() if future.done() else None
        if response is None or not response.success:
            message = (
                'service timed out'
                if response is None else response.message
            )
            raise RuntimeError(
                f'safe_park scene handshake failed: {message}'
            )
        self.get_logger().info(
            'WIDE_GO2_STARTER safe_park acknowledged by scene manager.'
        )

    def start_observation(self):
        deadline = time.monotonic() + self.wait_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.start_client.wait_for_service(timeout_sec=0.25):
                break
        else:
            raise RuntimeError(
                f'{self.observation_start_service} is unavailable.'
            )

        future = self.start_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=self.wait_timeout,
        )
        response = future.result() if future.done() else None
        if response is None or not response.success:
            message = (
                'service timed out'
                if response is None else response.message
            )
            raise RuntimeError(f'active observation start failed: {message}')
        self.get_logger().info(
            'WIDE_GO2_STARTER active observation started: '
            f'{response.message}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = SimActiveObservationStarter()
    try:
        node.move_to_safe_park()
        node.notify_scene_arm_parked()
        node.wait_for_scene()
        node.start_observation()
    except Exception as error:
        node.get_logger().fatal(str(error))
        raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
