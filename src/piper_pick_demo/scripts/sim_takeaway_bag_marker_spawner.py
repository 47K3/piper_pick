#!/usr/bin/env python3
"""Spawn a static bag whose body marker has a known handle transform."""

import math
from pathlib import Path
import sys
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

SCRIPT_DIRECTORY = Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))

from sim_aruco_marker_spawner import marker_pose_from_camera  # noqa: E402
from sim_aruco_marker_spawner import normalize_quaternion  # noqa: E402
from sim_aruco_marker_spawner import quaternion_multiply  # noqa: E402
from sim_aruco_marker_spawner import rotate_vector  # noqa: E402


def compose_transform(parent_position, parent_quaternion, translation,
                      quaternion):
    """Compose world->parent and parent->child xyzw transforms."""
    offset = rotate_vector(parent_quaternion, translation)
    return (
        tuple(
            origin + delta
            for origin, delta in zip(parent_position, offset)
        ),
        quaternion_multiply(parent_quaternion, quaternion),
    )


def bag_marker_model_xml(total_marker_size, script_uri, texture_uri,
                         handle_xyz):
    """Return a static bag-body, handle, and textured marker model."""
    marker_size = float(total_marker_size)
    hx, hy, hz = (float(value) for value in handle_xyz)
    if not math.isfinite(marker_size) or marker_size <= 0.0:
        raise ValueError('Marker size must be finite and positive.')
    if not all(math.isfinite(value) for value in (hx, hy, hz)):
        raise ValueError('Handle coordinates must be finite.')
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="takeaway_bag_body_marker">
    <static>true</static>
    <link name="bag_marker_link">
      <!-- The model frame is the printed-marker frame. -->
      <visual name="bag_body_visual">
        <pose>0 -0.035 -0.035 0 0 0</pose>
        <geometry><box><size>0.200 0.120 0.060</size></box></geometry>
        <material>
          <ambient>0.92 0.55 0.12 1</ambient>
          <diffuse>0.92 0.55 0.12 1</diffuse>
        </material>
      </visual>
      <collision name="bag_body_collision">
        <pose>0 -0.035 -0.037 0 0 0</pose>
        <geometry><box><size>0.190 0.110 0.050</size></box></geometry>
      </collision>

      <visual name="left_handle_strap">
        <pose>{hx - 0.050:.9f} {hy - 0.035:.9f} {hz:.9f} 0 0 0</pose>
        <geometry><box><size>0.012 0.070 0.012</size></box></geometry>
        <material><ambient>0.20 0.10 0.03 1</ambient></material>
      </visual>
      <visual name="right_handle_strap">
        <pose>{hx + 0.050:.9f} {hy - 0.035:.9f} {hz:.9f} 0 0 0</pose>
        <geometry><box><size>0.012 0.070 0.012</size></box></geometry>
        <material><ambient>0.20 0.10 0.03 1</ambient></material>
      </visual>
      <visual name="handle_grasp_patch">
        <pose>{hx:.9f} {hy:.9f} {hz:.9f} 0 0 0</pose>
        <geometry><box><size>0.112 0.014 0.014</size></box></geometry>
        <material><ambient>0.20 0.10 0.03 1</ambient></material>
      </visual>

      <visual name="body_marker_visual">
        <cast_shadows>false</cast_shadows>
        <pose>0 0 0.0005 0 0 0</pose>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>{marker_size:.9f} {marker_size:.9f}</size>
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
      <collision name="body_marker_collision">
        <pose>0 0 -0.001 0 0 0</pose>
        <geometry>
          <box><size>{marker_size:.9f} {marker_size:.9f} 0.002</size></box>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>'''


class SimTakeawayBagMarkerSpawner(Node):
    """Put a known body-marker/handle pair on the camera optical ray."""

    def __init__(self):
        super().__init__('sim_takeaway_bag_marker_spawner')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter(
            'camera_frame', 'camera_color_optical_frame'
        )
        self.declare_parameter(
            'model_name', 'takeaway_bag_body_marker'
        )
        self.declare_parameter('marker_id', 582)
        self.declare_parameter('marker_size', 0.05)
        self.declare_parameter('white_margin', 0.01)
        self.declare_parameter('camera_distance', 0.36)
        self.declare_parameter('wait_timeout_seconds', 30.0)
        self.declare_parameter(
            'marker_to_handle_xyz', [0.0, 0.09, -0.03]
        )
        self.declare_parameter(
            'marker_to_handle_quaternion', [0.0, 0.0, 0.0, 1.0]
        )
        self.declare_parameter(
            'marker_ground_truth_topic',
            '/aruco_handle_plan_sim/marker_ground_truth',
        )
        self.declare_parameter(
            'handle_ground_truth_topic',
            '/aruco_handle_plan_sim/handle_ground_truth',
        )

        self.world_frame = self._string('world_frame').lstrip('/')
        self.camera_frame = self._string('camera_frame').lstrip('/')
        self.model_name = self._string('model_name')
        self.marker_id = int(self.get_parameter('marker_id').value)
        if self.marker_id != 582:
            raise ValueError('Simulation texture only provides marker 582.')
        self.marker_size = self._positive('marker_size')
        self.white_margin = self._positive('white_margin')
        self.camera_distance = self._positive('camera_distance')
        self.wait_timeout = self._positive('wait_timeout_seconds')
        self.marker_to_handle_xyz = self._vector(
            'marker_to_handle_xyz', 3
        )
        self.marker_to_handle_quaternion = normalize_quaternion(
            self._vector('marker_to_handle_quaternion', 4)
        )
        marker_topic = self._string('marker_ground_truth_topic')
        handle_topic = self._string('handle_ground_truth_topic')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_publisher = self.create_publisher(
            PoseStamped, marker_topic, latched
        )
        self.handle_publisher = self.create_publisher(
            PoseStamped, handle_topic, latched
        )
        self.marker_ground_truth = None
        self.handle_ground_truth = None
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

    def _vector(self, name, length):
        values = tuple(
            float(value) for value in self.get_parameter(name).value
        )
        if len(values) != length or not all(
            math.isfinite(value) for value in values
        ):
            raise ValueError(f'{name} must contain {length} finite values.')
        return values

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
        marker_position, marker_quaternion = marker_pose_from_camera(
            camera_position,
            camera_quaternion,
            self.camera_distance,
        )
        handle_position, handle_quaternion = compose_transform(
            marker_position,
            marker_quaternion,
            self.marker_to_handle_xyz,
            self.marker_to_handle_quaternion,
        )

        demo_share = Path(get_package_share_directory('piper_pick_demo'))
        aruco_share = Path(get_package_share_directory('aruco_ros'))
        script_uri = (
            demo_share
            / 'models/aruco_marker_582/materials/scripts'
        ).as_uri()
        texture_uri = (aruco_share / 'etc').as_uri()

        request = SpawnEntity.Request()
        request.name = self.model_name
        request.robot_namespace = '/aruco_handle_plan_sim'
        request.reference_frame = self.world_frame
        request.xml = bag_marker_model_xml(
            self.marker_size + 2.0 * self.white_margin,
            script_uri,
            texture_uri,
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
            status = (
                'spawn service timed out'
                if result is None else result.status_message
            )
            raise RuntimeError(f'Failed to spawn bag model: {status}')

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
        self.get_logger().info(
            'SIM_BAG_MARKER_GROUND_TRUTH '
            f'marker=({marker_position[0]:.4f}, '
            f'{marker_position[1]:.4f}, {marker_position[2]:.4f}) '
            f'handle=({handle_position[0]:.4f}, '
            f'{handle_position[1]:.4f}, {handle_position[2]:.4f})'
        )

    def publish_ground_truth(self):
        if self.marker_ground_truth is None:
            return
        stamp = self.get_clock().now().to_msg()
        self.marker_ground_truth.header.stamp = stamp
        self.handle_ground_truth.header.stamp = stamp
        self.marker_publisher.publish(self.marker_ground_truth)
        self.handle_publisher.publish(self.handle_ground_truth)


def main(args=None):
    rclpy.init(args=args)
    node = SimTakeawayBagMarkerSpawner()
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
