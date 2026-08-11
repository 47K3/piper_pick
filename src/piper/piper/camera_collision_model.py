#!/usr/bin/env python3
"""Install calibrated D435 and optional table collision geometry in MoveIt."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.msg import CollisionObject
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


def make_box(
    object_id: str,
    frame_id: str,
    dimensions: tuple[float, float, float],
    pose: Pose,
) -> CollisionObject:
    """Create a MoveIt box collision object."""
    collision = CollisionObject()
    collision.header.frame_id = frame_id
    collision.id = object_id
    collision.pose.orientation.w = 1.0
    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = list(dimensions)
    collision.primitives = [primitive]
    collision.primitive_poses = [pose]
    collision.operation = CollisionObject.ADD
    return collision


def make_pose(
    xyz: tuple[float, float, float],
    quaternion=(0.0, 0.0, 0.0, 1.0),
) -> Pose:
    """Create a finite normalized pose from xyz and xyzw quaternion."""
    values = tuple(float(value) for value in xyz + tuple(quaternion))
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Collision pose contains NaN or Inf.')
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1.0e-9:
        raise ValueError('Collision quaternion has zero length.')
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = xyz
    pose.orientation.x = quaternion[0] / norm
    pose.orientation.y = quaternion[1] / norm
    pose.orientation.z = quaternion[2] / norm
    pose.orientation.w = quaternion[3] / norm
    return pose


def make_table_slabs(
    center_x: float,
    center_y: float,
    size_x: float,
    size_y: float,
    surface_z: float,
    thickness: float,
    cutout_half_size: float,
    collision_gap: float,
) -> list[CollisionObject]:
    """Build four table slabs around a square robot-base cutout."""
    min_x = center_x - size_x / 2.0
    max_x = center_x + size_x / 2.0
    min_y = center_y - size_y / 2.0
    max_y = center_y + size_y / 2.0
    left_width = -cutout_half_size - min_x
    right_width = max_x - cutout_half_size
    rear_depth = -cutout_half_size - min_y
    front_depth = max_y - cutout_half_size
    if min(left_width, right_width, rear_depth, front_depth) <= 0.0:
        raise ValueError('Table does not surround the configured base cutout.')
    z = surface_z - collision_gap - thickness / 2.0
    slabs = [
        (
            'servo_table_left',
            (left_width, size_y, thickness),
            (min_x + left_width / 2.0, center_y, z),
        ),
        (
            'servo_table_right',
            (right_width, size_y, thickness),
            (cutout_half_size + right_width / 2.0, center_y, z),
        ),
        (
            'servo_table_rear',
            (2.0 * cutout_half_size, rear_depth, thickness),
            (0.0, min_y + rear_depth / 2.0, z),
        ),
        (
            'servo_table_front',
            (2.0 * cutout_half_size, front_depth, thickness),
            (0.0, cutout_half_size + front_depth / 2.0, z),
        ),
    ]
    return [
        make_box(object_id, 'base_link', dimensions, make_pose(xyz))
        for object_id, dimensions, xyz in slabs
    ]


class CameraCollisionModel(Node):
    """Apply one calibrated D435 attached object and optional table slabs."""

    def __init__(self) -> None:
        super().__init__('piper_camera_collision_model')
        self.declare_parameter('parent_link', 'link6')
        self.declare_parameter('camera_x', -0.095132495458)
        self.declare_parameter('camera_y', 0.012920259279)
        self.declare_parameter('camera_z', 0.054793960284)
        self.declare_parameter('camera_qx', -0.005204711301)
        self.declare_parameter('camera_qy', -0.546972678233)
        self.declare_parameter('camera_qz', 0.027921389254)
        self.declare_parameter('camera_qw', 0.836668510384)
        # camera_link follows REP-103: x forward, y left, z up.  The D435
        # body is widest along local y, not along its viewing direction.
        self.declare_parameter('camera_size_x', 0.040)
        self.declare_parameter('camera_size_y', 0.100)
        self.declare_parameter('camera_size_z', 0.040)
        self.declare_parameter('add_table', False)
        self.declare_parameter('table_center_x', 0.10)
        self.declare_parameter('table_center_y', -0.05)
        self.declare_parameter('table_size_x', 1.20)
        self.declare_parameter('table_size_y', 1.10)
        self.declare_parameter('table_surface_z', 0.24)
        self.declare_parameter('table_thickness', 0.05)
        self.declare_parameter('base_cutout_half_size', 0.16)
        self.declare_parameter('collision_surface_gap', 0.005)

        self.client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene'
        )

    def build_scene(self) -> PlanningScene:
        parent = str(self.get_parameter('parent_link').value)
        xyz = tuple(
            float(self.get_parameter(name).value)
            for name in ('camera_x', 'camera_y', 'camera_z')
        )
        quaternion = tuple(
            float(self.get_parameter(name).value)
            for name in ('camera_qx', 'camera_qy', 'camera_qz', 'camera_qw')
        )
        dimensions = tuple(
            float(self.get_parameter(name).value)
            for name in ('camera_size_x', 'camera_size_y', 'camera_size_z')
        )
        if any(value <= 0.0 for value in dimensions):
            raise ValueError('Camera collision dimensions must be positive.')

        attached = AttachedCollisionObject()
        attached.link_name = parent
        attached.object = make_box(
            'piper_d435_collision',
            parent,
            dimensions,
            make_pose(xyz, quaternion),
        )
        attached.touch_links = [parent, 'gripper_base']

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        if bool(self.get_parameter('add_table').value):
            names = (
                'table_center_x',
                'table_center_y',
                'table_size_x',
                'table_size_y',
                'table_surface_z',
                'table_thickness',
                'base_cutout_half_size',
                'collision_surface_gap',
            )
            values = [float(self.get_parameter(name).value) for name in names]
            scene.world.collision_objects = make_table_slabs(*values)
        return scene

    def apply(self) -> bool:
        if not self.client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('/apply_planning_scene is unavailable.')
        request = ApplyPlanningScene.Request()
        request.scene = self.build_scene()
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            raise RuntimeError('Planning scene apply request timed out.')
        return bool(future.result().success)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraCollisionModel()
    try:
        if not node.apply():
            raise RuntimeError('MoveIt rejected the camera collision model.')
        node.get_logger().info(
            'Applied calibrated padded D435 collision box to link6.'
        )
    except Exception as error:
        node.get_logger().fatal(str(error))
        raise
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
