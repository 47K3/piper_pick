#!/usr/bin/env python3
"""Spawn a textured ArUco 582 target in front of the simulated D435."""

import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


def normalize_quaternion(quaternion):
    """Return a finite normalized xyzw quaternion."""
    values = tuple(float(value) for value in quaternion)
    norm = math.sqrt(sum(value * value for value in values))
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError('Quaternion must be finite and non-zero.')
    return tuple(value / norm for value in values)


def quaternion_multiply(left, right):
    """Multiply two xyzw quaternions."""
    lx, ly, lz, lw = normalize_quaternion(left)
    rx, ry, rz, rw = normalize_quaternion(right)
    return normalize_quaternion((
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ))


def rotate_vector(quaternion, vector):
    """Rotate a three-vector by an xyzw quaternion."""
    qx, qy, qz, qw = normalize_quaternion(quaternion)
    vx, vy, vz = (float(value) for value in vector)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def marker_pose_from_camera_offset(
    camera_position,
    camera_quaternion,
    optical_offset,
):
    """Place a camera-facing marker at an optical-frame XYZ offset."""
    offset_values = tuple(float(value) for value in optical_offset)
    if len(offset_values) != 3 or not all(
        math.isfinite(value) for value in offset_values
    ):
        raise ValueError('Marker optical offset must contain 3 finite values.')
    if offset_values[2] <= 0.0:
        raise ValueError('Marker optical Z must be positive.')
    offset = rotate_vector(camera_quaternion, offset_values)
    position = tuple(
        float(origin) + delta
        for origin, delta in zip(camera_position, offset)
    )
    # A marker's +Z normal faces the camera, opposite the viewing ray.
    orientation = quaternion_multiply(
        camera_quaternion,
        (1.0, 0.0, 0.0, 0.0),
    )
    return position, orientation


def marker_pose_from_camera(camera_position, camera_quaternion, distance):
    """Place marker +Z toward the camera along its optical +Z ray."""
    if not math.isfinite(distance) or distance <= 0.0:
        raise ValueError('Marker distance must be finite and positive.')
    return marker_pose_from_camera_offset(
        camera_position,
        camera_quaternion,
        (0.0, 0.0, distance),
    )


def marker_model_xml(total_size, script_uri, texture_uri):
    """Return a static, double-sided textured marker SDF model."""
    if not math.isfinite(total_size) or total_size <= 0.0:
        raise ValueError('Marker total size must be finite and positive.')
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="aruco_marker_582">
    <static>true</static>
    <link name="marker_link">
      <visual name="marker_visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>{total_size:.9f} {total_size:.9f}</size>
          </plane>
        </geometry>
        <material>
          <script>
            <uri>{script_uri}</uri>
            <uri>{texture_uri}</uri>
            <name>Aruco/Marker582</name>
          </script>
        </material>
      </visual>
      <collision name="marker_collision">
        <pose>0 0 -0.001 0 0 0</pose>
        <geometry>
          <box>
            <size>{total_size:.9f} {total_size:.9f} 0.002</size>
          </box>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>'''


class SimArucoMarkerSpawner(Node):
    """Spawn and continuously report the simulated marker ground truth."""

    def __init__(self):
        super().__init__('sim_aruco_marker_spawner')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter(
            'camera_frame', 'camera_color_optical_frame'
        )
        self.declare_parameter('model_name', 'aruco_marker_582')
        self.declare_parameter('marker_id', 582)
        self.declare_parameter('marker_size', 0.05)
        # The 700 px texture contains a 500 px marker and 100 px margin on
        # each side.  A 5 cm black marker therefore needs a 7 cm plane.
        self.declare_parameter('white_margin', 0.01)
        self.declare_parameter('camera_distance', 0.36)
        self.declare_parameter('wait_timeout_seconds', 30.0)
        self.declare_parameter(
            'ground_truth_topic', '/aruco_plan_sim/marker_ground_truth'
        )

        self.world_frame = self._string('world_frame').lstrip('/')
        self.camera_frame = self._string('camera_frame').lstrip('/')
        self.model_name = self._string('model_name')
        self.marker_id = int(self.get_parameter('marker_id').value)
        if self.marker_id != 582:
            raise ValueError('The installed simulation texture is marker 582.')
        self.marker_size = self._positive('marker_size')
        self.white_margin = self._positive('white_margin')
        self.camera_distance = self._positive('camera_distance')
        self.wait_timeout = self._positive('wait_timeout_seconds')
        self.ground_truth_topic = self._string('ground_truth_topic')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(
            PoseStamped, self.ground_truth_topic, qos
        )
        self.ground_truth = None
        self.create_timer(0.5, self.publish_ground_truth)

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

    def wait_for_camera_transform(self):
        deadline = time.monotonic() + self.wait_timeout
        last_error = 'transform has not been published'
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
        raise RuntimeError(
            f'Timed out waiting for {self.world_frame} -> '
            f'{self.camera_frame}: {last_error}'
        )

    def spawn(self):
        if not self.spawn_client.wait_for_service(
            timeout_sec=self.wait_timeout
        ):
            raise RuntimeError('/spawn_entity is unavailable.')
        transform = self.wait_for_camera_transform().transform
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
        position, orientation = marker_pose_from_camera(
            camera_position,
            camera_quaternion,
            self.camera_distance,
        )

        demo_share = Path(get_package_share_directory('piper_pick_demo'))
        aruco_share = Path(get_package_share_directory('aruco_ros'))
        script_uri = (
            demo_share
            / 'models/aruco_marker_582/materials/scripts'
        ).as_uri()
        texture_uri = (aruco_share / 'etc').as_uri()
        texture_path = (
            aruco_share / 'etc/marker582_5cm_margin_2cm.jpg'
        )
        if not texture_path.is_file():
            raise RuntimeError(f'Marker texture is missing: {texture_path}')

        request = SpawnEntity.Request()
        request.name = self.model_name
        request.robot_namespace = '/aruco_plan_sim'
        request.reference_frame = self.world_frame
        request.xml = marker_model_xml(
            self.marker_size + 2.0 * self.white_margin,
            script_uri,
            texture_uri,
        )
        request.initial_pose.position.x = position[0]
        request.initial_pose.position.y = position[1]
        request.initial_pose.position.z = position[2]
        request.initial_pose.orientation.x = orientation[0]
        request.initial_pose.orientation.y = orientation[1]
        request.initial_pose.orientation.z = orientation[2]
        request.initial_pose.orientation.w = orientation[3]

        future = self.spawn_client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self.wait_timeout
        )
        result = future.result() if future.done() else None
        if result is None or not result.success:
            message = (
                'spawn service timed out'
                if result is None
                else result.status_message
            )
            raise RuntimeError(f'Failed to spawn simulated marker: {message}')

        self.ground_truth = PoseStamped()
        self.ground_truth.header.frame_id = self.world_frame
        self.ground_truth.pose = request.initial_pose
        self.publish_ground_truth()
        self.get_logger().info(
            'SIM_MARKER_GROUND_TRUTH '
            f'frame={self.world_frame} x={position[0]:.4f} '
            f'y={position[1]:.4f} z={position[2]:.4f} '
            f'distance={self.camera_distance:.3f} marker_id=582'
        )

    def publish_ground_truth(self):
        if self.ground_truth is None:
            return
        self.ground_truth.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.ground_truth)


def main(args=None):
    rclpy.init(args=args)
    node = SimArucoMarkerSpawner()
    try:
        node.spawn()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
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
