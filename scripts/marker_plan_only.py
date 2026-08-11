#!/usr/bin/env python3
"""Plan a collision-checked Piper standoff from a live ArUco TF.

This program is deliberately plan-only.  It has no trajectory execution client
and never publishes joint commands.
"""

import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionIK, GetStateValidity
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener


ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]


def quaternion_multiply(a, b):
    """Return quaternion a*b; tuples use ROS xyzw order."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def world_yaw(quaternion, angle):
    half = angle / 2.0
    return quaternion_multiply((0.0, 0.0, math.sin(half), math.cos(half)), quaternion)


class MarkerPlanOnly(Node):
    def __init__(self):
        super().__init__("marker_plan_only")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("marker_frame", "aruco_marker_582")
        self.declare_parameter("tcp_frame", "tcp_link")
        self.declare_parameter("radial_offset", 0.10)
        self.declare_parameter("height_offset", 0.12)

        self.base_frame = self.get_parameter("base_frame").value
        self.marker_frame = self.get_parameter("marker_frame").value
        self.tcp_frame = self.get_parameter("tcp_frame").value
        self.radial_offset = float(self.get_parameter("radial_offset").value)
        self.height_offset = float(self.get_parameter("height_offset").value)

        self.tf_buffer = Buffer(cache_time=RclpyDuration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_joints = None
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)

        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.validity_client = self.create_client(
            GetStateValidity, "/check_state_validity"
        )
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        display_qos = QoSProfile(depth=1)
        display_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.display_pub = self.create_publisher(
            DisplayTrajectory, "/display_planned_path", display_qos
        )

    def _on_joints(self, message):
        if all(name in message.name for name in ARM_JOINTS):
            self.latest_joints = message

    def wait_for_inputs(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        marker_tf = None
        tcp_tf = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                marker_tf = self.tf_buffer.lookup_transform(
                    self.base_frame, self.marker_frame, Time()
                )
                tcp_tf = self.tf_buffer.lookup_transform(
                    self.base_frame, self.tcp_frame, Time()
                )
            except TransformException:
                continue
            if self.latest_joints is not None:
                return marker_tf, tcp_tf
        raise RuntimeError(
            "Timed out waiting for marker TF, TCP TF, or /joint_states"
        )

    def wait_for_services(self, timeout=10.0):
        for name, client in (
            ("/compute_ik", self.ik_client),
            ("/check_state_validity", self.validity_client),
            ("/plan_kinematic_path", self.plan_client),
        ):
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError(f"MoveIt service unavailable: {name}")

    def current_robot_state(self):
        state = RobotState()
        state.joint_state = self.latest_joints
        state.is_diff = False
        return state

    def call(self, client, request, timeout):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("ROS service call timed out")
        return future.result()

    def solve_ik(self, position, orientation):
        request = GetPositionIK.Request()
        request.ik_request.group_name = "arm"
        request.ik_request.robot_state = self.current_robot_state()
        request.ik_request.avoid_collisions = True
        request.ik_request.ik_link_name = self.tcp_frame
        request.ik_request.pose_stamped.header.frame_id = self.base_frame
        request.ik_request.pose_stamped.pose.position.x = position[0]
        request.ik_request.pose_stamped.pose.position.y = position[1]
        request.ik_request.pose_stamped.pose.position.z = position[2]
        request.ik_request.pose_stamped.pose.orientation.x = orientation[0]
        request.ik_request.pose_stamped.pose.orientation.y = orientation[1]
        request.ik_request.pose_stamped.pose.orientation.z = orientation[2]
        request.ik_request.pose_stamped.pose.orientation.w = orientation[3]
        request.ik_request.timeout = Duration(sec=2, nanosec=0)
        return self.call(self.ik_client, request, 4.0)

    def state_is_valid(self, state):
        request = GetStateValidity.Request()
        request.robot_state = state
        request.group_name = "arm"
        return self.call(self.validity_client, request, 4.0)

    def plan(self, goal_state):
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = "arm"
        motion.start_state = self.current_robot_state()
        motion.num_planning_attempts = 20
        motion.allowed_planning_time = 10.0
        motion.max_velocity_scaling_factor = 0.02
        motion.max_acceleration_scaling_factor = 0.002

        positions = dict(zip(goal_state.joint_state.name, goal_state.joint_state.position))
        goal = Constraints()
        goal.name = "marker_safe_standoff"
        for joint in ARM_JOINTS:
            constraint = JointConstraint()
            constraint.joint_name = joint
            constraint.position = positions[joint]
            constraint.tolerance_above = 0.005
            constraint.tolerance_below = 0.005
            constraint.weight = 1.0
            goal.joint_constraints.append(constraint)
        motion.goal_constraints = [goal]
        return self.call(self.plan_client, request, 15.0)

    def candidate_targets(self, marker_tf, tcp_tf):
        marker = marker_tf.transform.translation
        radius = math.hypot(marker.x, marker.y)
        if radius < 1.0e-6:
            raise RuntimeError("Marker is too close to the base axis")
        ux, uy = marker.x / radius, marker.y / radius
        current_q = tcp_tf.transform.rotation
        current_orientation = (current_q.x, current_q.y, current_q.z, current_q.w)

        radial_offsets = [
            self.radial_offset,
            self.radial_offset + 0.05,
            max(0.05, self.radial_offset - 0.05),
        ]
        height_offsets = [self.height_offset, self.height_offset + 0.04]
        yaw_offsets = [0.0, math.radians(30.0), math.radians(-30.0)]
        for radial_offset in radial_offsets:
            for height_offset in height_offsets:
                position = (
                    marker.x - ux * radial_offset,
                    marker.y - uy * radial_offset,
                    marker.z + height_offset,
                )
                for yaw_offset in yaw_offsets:
                    yield position, world_yaw(current_orientation, yaw_offset)

    def run(self):
        marker_tf, tcp_tf = self.wait_for_inputs()
        self.wait_for_services()
        marker = marker_tf.transform.translation
        print(
            "MARKER base_link: "
            f"x={marker.x:.4f}, y={marker.y:.4f}, z={marker.z:.4f} m"
        )
        print("MODE: PLAN_ONLY (no execution client, no joint command publisher)")

        for index, (position, orientation) in enumerate(
            self.candidate_targets(marker_tf, tcp_tf), start=1
        ):
            ik = self.solve_ik(position, orientation)
            if ik.error_code.val != 1:
                print(f"candidate {index:02d}: IK rejected ({ik.error_code.val})")
                continue
            validity = self.state_is_valid(ik.solution)
            if not validity.valid:
                print(f"candidate {index:02d}: collision/state invalid")
                continue
            result = self.plan(ik.solution)
            response = result.motion_plan_response
            if response.error_code.val != 1:
                print(
                    f"candidate {index:02d}: planning rejected "
                    f"({response.error_code.val})"
                )
                continue

            trajectory = response.trajectory.joint_trajectory
            goal_positions = dict(
                zip(ik.solution.joint_state.name, ik.solution.joint_state.position)
            )
            joint_degrees = [math.degrees(goal_positions[j]) for j in ARM_JOINTS]
            duration = 0.0
            if trajectory.points:
                end = trajectory.points[-1].time_from_start
                duration = end.sec + end.nanosec * 1.0e-9
            print(
                "PLAN SUCCESS\n"
                f"  TCP target: x={position[0]:.4f}, y={position[1]:.4f}, "
                f"z={position[2]:.4f} m\n"
                "  target joints [deg]: "
                + ", ".join(
                    f"J{joint_index}={angle:.2f}"
                    for joint_index, angle in enumerate(joint_degrees, start=1)
                )
                + f"\n  trajectory: {len(trajectory.points)} points, "
                f"{duration:.2f} s, MoveIt planning time "
                f"{response.planning_time:.3f} s"
            )
            display = DisplayTrajectory()
            display.model_id = "piper"
            display.trajectory_start = response.trajectory_start
            display.trajectory = [response.trajectory]
            self.display_pub.publish(display)
            print("Published once on /display_planned_path for RViz.")
            for _ in range(20):
                rclpy.spin_once(self, timeout_sec=0.1)
            return 0

        print("PLAN FAILED: no collision-free IK/plan candidate was found")
        return 2


def main():
    rclpy.init()
    node = MarkerPlanOnly()
    try:
        return node.run()
    except Exception as error:  # concise terminal diagnosis for field use
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
