#!/usr/bin/env python3

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class GripperMirrorController(Node):
    """Mirror the joint7 position command onto joint8."""

    def __init__(self):
        super().__init__("gripper_mirror_controller")

        self.subscription = self.create_subscription(
            JointTrajectoryControllerState,
            "/gripper_controller/controller_state",
            self.joint_state_callback,
            10,
        )
        self.publisher = self.create_publisher(
            JointTrajectory,
            "/gripper8_controller/joint_trajectory",
            10,
        )
        self.timer = self.create_timer(0.02, self.publish_joint8_command)
        self.joint7_position = None

    def joint_state_callback(self, message):
        try:
            joint_index = message.joint_names.index("joint7")
            self.joint7_position = message.reference.positions[joint_index]
        except ValueError:
            self.get_logger().warning(
                "joint7 not found in /gripper_controller/controller_state"
            )

    def publish_joint8_command(self):
        if self.joint7_position is None:
            return

        trajectory = JointTrajectory()
        trajectory.joint_names = ["joint8"]

        point = JointTrajectoryPoint()
        point.positions = [-self.joint7_position]
        trajectory.points.append(point)

        self.publisher.publish(trajectory)


def main(args=None):
    rclpy.init(args=args)
    node = GripperMirrorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
