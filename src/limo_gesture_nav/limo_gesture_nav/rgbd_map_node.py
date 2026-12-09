"""Accumulate a colored voxel map from registered RGB-D and the 2D SLAM TF."""

import os
from math import atan2, cos, sin
from pathlib import Path
import tempfile
from time import monotonic

import cv2
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .scan_localization import angle_delta


OPTICAL_TO_BODY = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
CLOUD_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
PLY_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                      ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])
MAX_VOXELS = 160_000


def load_saved_points(path):
    with Path(path).open('rb') as stream:
        header = []
        for _ in range(16):
            line = stream.readline(130).strip()
            header.append(line)
            if line == b'end_header':
                break
        if (len(header) != 11 or header[:3] != [b'ply', b'format binary_little_endian 1.0',
                                                  b'comment ROS map frame, units meters']
                or not header[3].startswith(b'element vertex ')
                or header[4:] != [b'property float x', b'property float y', b'property float z',
                                  b'property uchar red', b'property uchar green', b'property uchar blue',
                                  b'end_header']):
            raise ValueError('Expected a binary PLY saved by the LIMO 3D mapping node')
        count = int(header[3].split()[-1])
        if not 0 < count <= MAX_VOXELS:
            raise ValueError('Invalid vertex count in saved 3D map')
        raw = stream.read(count * PLY_DTYPE.itemsize + 1)
        if len(raw) != count * PLY_DTYPE.itemsize:
            raise ValueError('Saved 3D map does not match its declared vertex count')
    records = np.frombuffer(raw, dtype=PLY_DTYPE)
    points = np.column_stack([records[name] for name in ('x', 'y', 'z')])
    if not np.isfinite(points).all():
        raise ValueError('Saved 3D map contains nonfinite coordinates')
    return points, np.column_stack([records[name] for name in ('red', 'green', 'blue')])


def rotation_from_rpy(roll, pitch, yaw):
    x, y, z = ((cos(a), sin(a)) for a in (roll, pitch, yaw))
    rx = np.array([[1., 0., 0.], [0., x[0], -x[1]], [0., x[1], x[0]]])
    ry = np.array([[y[0], 0., y[1]], [0., 1., 0.], [-y[1], 0., y[0]]])
    rz = np.array([[z[0], -z[1], 0.], [z[1], z[0], 0.], [0., 0., 1.]])
    return rz @ ry @ rx


def transform_matrix(t):
    q = t.rotation
    x, y, z, w = np.array([q.x, q.y, q.z, q.w]) / np.linalg.norm([q.x, q.y, q.z, q.w])
    rotation = np.array([[1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
                         [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
                         [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]])
    return rotation, np.array([t.translation.x, t.translation.y, t.translation.z])


def pixel_rays(info, stride):
    v, u = np.mgrid[0:info.height:stride, 0:info.width:stride]
    uv = np.stack((u, v), axis=-1).astype(np.float64)
    k = np.asarray(info.k).reshape(3, 3)
    distortion = np.asarray(info.d)
    if not np.any(distortion):
        normalized = (uv - k[:2, 2]) / [k[0, 0], k[1, 1]]
    elif info.distortion_model == 'plumb_bob':
        normalized = cv2.undistortPoints(uv.reshape(-1, 1, 2), k, distortion).reshape(uv.shape)
    elif info.distortion_model in ('realsense_modified_brown_conrady', 'realsense_inverse_brown_conrady'):
        measured = (uv - k[:2, 2]) / [k[0, 0], k[1, 1]]
        normalized = measured.copy()
        k1, k2, p1, p2, k3 = distortion
        for _ in range(10):
            x, y = normalized[..., 0], normalized[..., 1]
            r2 = x*x + y*y
            radial = 1 + r2*(k1 + r2*(k2 + r2*k3))
            if info.distortion_model == 'realsense_inverse_brown_conrady':
                x, y = x / radial, y / radial
                normalized = (measured - np.stack((2*p1*x*y + p2*(r2 + 2*x*x),
                                                     2*p2*x*y + p1*(r2 + 2*y*y)), axis=-1)) / radial[..., None]
            else:
                x, y = x * radial, y * radial
                projected = np.stack((x + 2*p1*x*y + p2*(r2 + 2*x*x),
                                      y + 2*p2*x*y + p1*(r2 + 2*y*y)), axis=-1)
                normalized += measured - projected
    else:
        raise ValueError(f'Unsupported camera distortion model: {info.distortion_model}')
    return np.dstack((normalized, np.ones(v.shape)))


class RgbdMap(Node):
    def __init__(self):
        super().__init__('limo_rgbd_map')
        self.declare_parameter('use_camera_mount', False)
        self.declare_parameter('camera_pose_xyz_rpy', [0.] * 6)
        self.declare_parameter('save_path', '')
        self.declare_parameter('resume_path', '')
        self.declare_parameter('voxel_size', .04)
        self.voxel_size = self.get_parameter('voxel_size').value
        self.mount = None
        if self.get_parameter('use_camera_mount').value:
            x, y, z, roll, pitch, yaw = self.get_parameter('camera_pose_xyz_rpy').value
            self.mount = rotation_from_rpy(roll, pitch, yaw) @ OPTICAL_TO_BODY, np.array([x, y, z])
        if not .015 <= self.voxel_size <= .20:
            raise ValueError('voxel_size must be between 0.015 and 0.20 m')
        self.last_pose = self.pending = self.info = self.rays = None
        self.voxels = {}
        resume = self.get_parameter('resume_path').value
        self.previous_map = load_saved_points(resume) if resume else None
        self.frames = 0
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, latched)
        self.live_pub = self.create_publisher(PointCloud2, '/limo/rgbd/live_points', qos_profile_sensor_data)
        self.map_pub = self.create_publisher(PointCloud2, '/limo/rgbd/map_points', latched)
        self.color = Subscriber(self, Image, '/camera/color/image_raw', qos_profile=qos_profile_sensor_data)
        self.depth = Subscriber(self, Image, '/camera/depth/image_raw', qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.color, self.depth], 6, .055)
        self.sync.registerCallback(self.accept_pair)
        self.create_timer(.15, self.integrate)
        self.create_timer(1., self.publish_map)
        self.create_service(Trigger, '/limo/rgbd/save', self.save)

    def on_info(self, msg):
        if (msg.width < 1 or msg.height < 1 or not np.all(np.isfinite(msg.k))
                or not np.all(np.isfinite(msg.d)) or min(msg.k[0], msg.k[4]) <= 0.):
            self.get_logger().error('Invalid RGB camera calibration')
            return
        try:
            self.rays = pixel_rays(msg, 3)
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        if not np.all(np.isfinite(self.rays)):
            self.get_logger().error('Invalid camera rays')
            self.rays = None
            return
        self.info = msg
        self.get_logger().info(f'Camera calibration received for {msg.width} x {msg.height} RGB-D')

    def accept_pair(self, color, depth):
        if color.header.frame_id == depth.header.frame_id:
            self.pending = monotonic(), color, depth

    def attach_to_odometry(self, frame, stamp):
        try:
            if self.mount is None:
                return transform_matrix(self.tf.lookup_transform('odom', frame, stamp).transform)
            rotation, origin = transform_matrix(self.tf.lookup_transform('odom', 'base_link', stamp).transform)
            return rotation @ self.mount[0], origin + rotation @ self.mount[1]
        except TransformException:
            return None

    def cloud(self, points, colors, frame, stamp):
        packed = np.empty(len(points), dtype=CLOUD_DTYPE)
        packed['x'], packed['y'], packed['z'] = points.T
        r, g, b = colors.astype(np.uint32).T
        packed['rgb'] = r << 16 | g << 8 | b
        msg = PointCloud2()
        msg.header.frame_id, msg.header.stamp = frame, stamp
        msg.height, msg.width = 1, len(points)
        msg.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(CLOUD_DTYPE.names)]
        msg.is_dense = True
        msg.point_step, msg.row_step = CLOUD_DTYPE.itemsize, packed.nbytes
        msg.data = packed.tobytes()
        return msg

    def integrate(self):
        if self.previous_map is not None:
            try:
                transform = self.tf.lookup_transform('odom', 'map', Time()).transform
            except TransformException:
                return
            rotation, origin = transform_matrix(transform)
            points, colors = self.previous_map
            self.add_voxels(points @ rotation.T + origin, colors)
            self.previous_map = None
            self.get_logger().info(f'Restored {len(self.voxels)} 3D map voxels')
        if self.info is None or self.pending is None:
            return
        received, color, depth = self.pending
        if monotonic() - received > .8:
            self.pending = None
            return
        if (depth.header.frame_id != self.info.header.frame_id or depth.encoding != '16UC1'
                or (depth.width, depth.height) != (self.info.width, self.info.height)
                or (depth.width, depth.height) != (color.width, color.height)):
            self.pending = None
            return
        stamp = Time.from_msg(depth.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds
        if not 0 <= age <= 800_000_000:
            self.pending = None
            return
        pose = self.attach_to_odometry(depth.header.frame_id, stamp)
        if pose is None and self.mount is not None:
            return
        self.pending = None
        distance = self.bridge.imgmsg_to_cv2(depth, 'passthrough')[::3, ::3] * .001
        rgb = self.bridge.imgmsg_to_cv2(color, 'rgb8')[::3, ::3]
        valid = (distance >= .40) & (distance <= 4.)
        if np.count_nonzero(valid) < 50:
            return
        points = self.rays[valid] * distance[valid, None]
        colors = rgb[valid]
        self.live_pub.publish(self.cloud(points, colors, depth.header.frame_id, depth.header.stamp))
        if pose is None:
            self.get_logger().warning('No camera-to-odometry transform yet', throttle_duration_sec=6.)
            return
        rotation, origin = pose
        heading = atan2(rotation[1, 2], rotation[0, 2])
        if self.last_pose is not None:
            moved = np.linalg.norm(origin - self.last_pose[0])
            turned = abs(angle_delta(heading, self.last_pose[1]))
            if moved < .075 and turned < .10:
                return
        self.last_pose = origin, heading
        self.add_voxels(points @ rotation.T + origin, colors)
        self.frames += 1
        self.get_logger().info(f'3D map: {self.frames} new viewpoints, {len(self.voxels)} voxels',
                               throttle_duration_sec=3.)

    def add_voxels(self, points, colors):
        cell = np.floor(points / self.voxel_size).astype(np.int32)
        _, indices = np.unique(cell, axis=0, return_index=True)
        for index in indices:
            key = tuple(cell[index])
            if key in self.voxels or len(self.voxels) < MAX_VOXELS:
                self.voxels[key] = points[index], colors[index]

    def map_points(self):
        if not self.voxels:
            return None
        try:
            t = self.tf.lookup_transform('map', 'odom', Time()).transform
        except TransformException:
            return None
        rotation, origin = transform_matrix(t)
        points, colors = zip(*self.voxels.values())
        return np.asarray(points) @ rotation.T + origin, np.asarray(colors)

    def publish_map(self):
        values = self.map_points()
        if values is not None:
            self.map_pub.publish(self.cloud(*values, 'map', self.get_clock().now().to_msg()))

    def save(self, _request, response):
        path = Path(self.get_parameter('save_path').value)
        values = self.map_points()
        if values is None or not path.is_absolute() or path.suffix.lower() != '.ply':
            response.message = 'Need mapped points and an absolute .ply save_path.'
            return response
        points, colors = values
        record = np.empty(len(points), dtype=PLY_DTYPE)
        record['x'], record['y'], record['z'] = points.T
        record['red'], record['green'], record['blue'] = colors.T
        header = ('ply\nformat binary_little_endian 1.0\ncomment ROS map frame, units meters\n'
                  f'element vertex {len(record)}\nproperty float x\nproperty float y\nproperty float z\n'
                  'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.rgbd-', delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(header.encode('ascii'))
                stream.write(record.tobytes())
            os.replace(temporary, path)
        except OSError as error:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
            response.message = str(error)
            return response
        response.success = True
        response.message = f'Saved {len(record)} points from {self.frames} viewpoints to {path}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RgbdMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
