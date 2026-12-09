import json
import os
import re
import select
import shlex
import struct
import subprocess
from pathlib import Path
from time import monotonic, time_ns
import zlib

from ament_index_python.packages import get_package_share_directory
from array import array
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


PACKET_SIZE = struct.Struct('!II')
COMMAND = struct.Struct('!qdd')
SCAN_FIELDS = ('angle_min', 'angle_max', 'angle_increment', 'time_increment', 'scan_time',
               'range_min', 'range_max')


def decode_rgbd(header, payload):
    width, height, step = header['width'], header['height'], header['step']
    color_bytes = header['color_bytes']
    if (width != 640 or height not in (400, 480) or step != 1280
            or not 0 < color_bytes < len(payload)):
        raise ValueError('Unexpected registered depth format')
    if not header['color_frame'] or header['color_frame'] != header['depth_frame']:
        raise ValueError('Registered depth must be in the RGB optical frame')
    color = cv2.imdecode(np.frombuffer(payload[:color_bytes], dtype=np.uint8), cv2.IMREAD_COLOR)
    if color is None or color.shape != (480, 640, 3):
        raise ValueError('Expected a 640x480 RGB image')
    # Orbbec DaBai's depth-to-color registration uses the top 640x400 RGB ROI.
    color = np.ascontiguousarray(color[:height, :])
    depth_frame_size = height * step
    decoder = zlib.decompressobj()
    depth_bytes = decoder.decompress(payload[color_bytes:], depth_frame_size + 1)
    if len(depth_bytes) != depth_frame_size or not decoder.eof or decoder.unused_data:
        raise ValueError('Invalid registered depth frame size')
    depth_type = '>u2' if header['bigendian'] else '<u2'
    depth = np.frombuffer(depth_bytes, dtype=depth_type).reshape(height, width)
    return color, depth.astype(np.uint16, copy=False)


def clock_offset(ssh):
    # Use the fastest round trip and its earliest possible PC timestamp so an
    # uncertain offset never turns an actual sensor sample into a future frame.
    samples = []
    for _ in range(3):
        before = time_ns()
        remote = int(subprocess.check_output(ssh + ['date +%s%N'], timeout=8))
        samples.append((time_ns() - before, before - remote))
    rtt, offset = min(samples)
    if rtt > 300_000_000:
        raise RuntimeError('SSH latency is too high to timestamp the sensor frames')
    return offset, rtt


def limo_ssh(target, control):
    if not re.fullmatch(r'(?:[A-Za-z0-9_][A-Za-z0-9_.-]*@)?[A-Za-z0-9][A-Za-z0-9_.-]*', target):
        raise ValueError('Specify an SSH host or user@host')
    ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
           '-o', 'ConnectTimeout=6', '-o', 'ForwardAgent=no', '-o', 'ServerAliveInterval=4',
           '-o', 'ServerAliveCountMax=2']
    if control:
        if not Path(control).is_socket():
            raise ValueError('The SSH shared connection socket does not exist')
        ssh.extend(['-S', control])
    return ssh + ['--', target]


def assign_vector(message, values):
    message.x, message.y, message.z = values[:3]
    if len(values) == 4:
        message.w = values[3]


class Ros1SensorBridge(Node):
    def __init__(self):
        super().__init__('ros1_sensor_bridge')
        self.declare_parameter('ssh_target', '')
        self.declare_parameter('ssh_control_path', '')
        self.declare_parameter('camera', 'orbbec')
        self.declare_parameter('control_mode', 'off')
        target = self.get_parameter('ssh_target').value
        control = self.get_parameter('ssh_control_path').value
        self.camera = self.get_parameter('camera').value
        self.control_mode = self.get_parameter('control_mode').value
        if self.camera not in ('orbbec', 'realsense', 'none'):
            raise ValueError('Choose orbbec, realsense, or none')
        if self.control_mode not in ('off', 'verify', 'drive'):
            raise ValueError('Choose off, verify, or drive')
        self.max_rgbd_age_ns = 600_000_000 if self.camera == 'realsense' else 350_000_000
        self.ssh = limo_ssh(target, control)
        self.image_bridge = CvBridge()
        self.scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        image_qos = QoSProfile(depth=4)
        self.color = self.create_publisher(Image, '/camera/color/image_raw', image_qos)
        self.depth = self.create_publisher(Image, '/camera/depth/image_raw', image_qos)
        self.camera_info = self.create_publisher(CameraInfo, '/camera/color/camera_info', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.rgbd_count = self.scan_count = 0
        self.last_rgbd = None
        self.process = None
        self.odom_count = 0
        self.last_control = None
        self.static_frames = {}
        if self.control_mode != 'off':
            topic = ('/limo/stationary_test/cmd_vel' if self.control_mode == 'verify'
                     else '/limo/control/cmd_vel')
            self.create_subscription(Twist, topic, self.receive_control, 1)
            self.create_timer(0.05, self.send_control)
            self.odom = self.create_publisher(Odometry, '/odom', 10)
            self.tf = self.create_publisher(TFMessage, '/tf', 10)
            self.tf_static = self.create_publisher(TFMessage, '/tf_static', QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.drive_status = self.create_publisher(String, '/limo/control/status', 5)

    def start(self):
        self.offset, rtt = clock_offset(self.ssh)
        scripts = Path(get_package_share_directory('limo_gesture_nav')) / 'scripts'
        source = scripts / 'limo_ros1_sensor_source.sh'
        if self.control_mode == 'off':
            with source.open('rb') as script:
                self.process = subprocess.Popen(self.ssh + [f'bash -s -- {self.camera}'],
                                                stdin=script, stdout=subprocess.PIPE, bufsize=0)
        else:
            if rtt > 100_000_000:
                raise RuntimeError('SSH latency exceeds the drive command clock tolerance')
            guard = (scripts / 'limo_ros1_drive_guard.py').read_text(encoding='utf-8')
            script = source.read_text(encoding='utf-8').replace('__LIMO_DRIVE_GUARD_SOURCE__', guard)
            command = f'bash -c {shlex.quote(script)} limo_bridge {self.camera} {self.control_mode}'
            self.process = subprocess.Popen(self.ssh + [command], stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE, bufsize=0)
            os.set_blocking(self.process.stdin.fileno(), False)
        self.get_logger().info(f'Waiting for LIMO sensors over SSH, RTT {rtt / 1e6:.0f} ms')

    def receive_control(self, msg):
        self.last_control = (monotonic(), msg.linear.x, msg.angular.z)

    def send_control(self):
        if self.last_control is None:
            return
        received, linear, angular = self.last_control
        if monotonic() - received > 0.15:
            return  # Let the remote watchdog expire when this input goes silent.
        self.write_control(linear, angular)

    def write_control(self, linear, angular):
        packet = COMMAND.pack(time_ns() - self.offset, linear, angular)
        try:
            # A packet is smaller than PIPE_BUF, so this nonblocking write is atomic.
            os.write(self.process.stdin.fileno(), packet)
        except BlockingIOError:
            pass

    def publish_base_packet(self, kind, header):
        if kind == 'drive_status':
            status = header['status']
            if -50_000_000 <= time_ns() - (status['stamp'] + self.offset) <= 450_000_000:
                self.drive_status.publish(String(data=json.dumps(status)))
            return
        stamp = Time(nanoseconds=header['stamp'] + self.offset).to_msg()
        if kind == 'odom':
            msg = Odometry()
            msg.header.stamp = stamp
            msg.header.frame_id, msg.child_frame_id = header['frame'], header['child']
            assign_vector(msg.pose.pose.position, header['position'])
            assign_vector(msg.pose.pose.orientation, header['orientation'])
            assign_vector(msg.twist.twist.linear, header['linear'])
            assign_vector(msg.twist.twist.angular, header['angular'])
            msg.pose.covariance = header['pose_covariance']
            msg.twist.covariance = header['twist_covariance']
            self.odom.publish(msg)
            self.odom_count += 1
        else:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id, tf.child_frame_id = header['frame'], header['child']
            assign_vector(tf.transform.translation, header['translation'])
            assign_vector(tf.transform.rotation, header['rotation'])
            if header['static']:
                self.static_frames[tf.child_frame_id] = tf
                self.tf_static.publish(TFMessage(transforms=list(self.static_frames.values())))
            else:
                self.tf.publish(TFMessage(transforms=[tf]))

    def publish_packet(self, header, payload):
        kind = header['kind']
        if kind == 'scan':
            msg = LaserScan()
            msg.header.stamp = Time(nanoseconds=header['stamp'] + self.offset).to_msg()
            msg.header.frame_id = header['frame'].lstrip('/')
            for field in SCAN_FIELDS:
                setattr(msg, field, header[field])
            ranges, intensities = header['range_count'], header['intensity_count']
            values = struct.unpack(f'<{ranges + intensities}f', payload)
            msg.ranges = array('f', values[:ranges])
            msg.intensities = array('f', values[ranges:])
            self.scan.publish(msg)
            self.scan_count += 1
        elif kind == 'rgbd':
            first = min(header['color_stamp'], header['depth_stamp']) + self.offset
            if not 0 <= time_ns() - first <= self.max_rgbd_age_ns:
                return
            color, depth = decode_rgbd(header, payload)
            # Reduce DDS fragmentation while keeping both images in the same ROI.
            size = (color.shape[1] // 2, color.shape[0] // 2)
            color = cv2.resize(color, size, interpolation=cv2.INTER_AREA)
            depth = cv2.resize(depth, size, interpolation=cv2.INTER_NEAREST_EXACT)
            rgb_msg = self.image_bridge.cv2_to_imgmsg(color, encoding='bgr8')
            depth_msg = self.image_bridge.cv2_to_imgmsg(depth, encoding='16UC1')
            for image, key in ((rgb_msg, 'color_stamp'), (depth_msg, 'depth_stamp')):
                image.header.stamp = Time(nanoseconds=header[key] + self.offset).to_msg()
                image.header.frame_id = header['color_frame']
            self.color.publish(rgb_msg)
            self.depth.publish(depth_msg)
            self.rgbd_count += 1
            self.last_rgbd = monotonic()
        elif kind == 'camera_info':
            width, height = header['width'], header['height']
            if (width, height) != (640, 480):
                raise ValueError('Unexpected RealSense camera calibration resolution')
            info = CameraInfo()
            info.header.stamp = Time(nanoseconds=header['stamp'] + self.offset).to_msg()
            info.header.frame_id = header['frame']
            info.width, info.height = width // 2, height // 2
            info.distortion_model = header['model']
            info.d, info.k, info.r, info.p = (header[key] for key in ('d', 'k', 'r', 'p'))
            # The RGB area resize and the depth nearest resize share pixel centers.
            for matrix, focal, centers in ((info.k, (0, 4), (2, 5)), (info.p, (0, 3, 5, 7), (2, 6))):
                for index in focal:
                    matrix[index] *= .5
                for index in centers:
                    matrix[index] = (matrix[index] + .5) * .5 - .5
            self.camera_info.publish(info)
        elif kind in ('odom', 'tf', 'drive_status') and self.control_mode != 'off':
            self.publish_base_packet(kind, header)
        elif kind != 'heartbeat':
            raise ValueError(f'Unexpected sensor packet {kind}')

    def run(self):
        self.start()
        pipe = self.process.stdout
        buffer = bytearray()
        last_packet = last_report = started = monotonic()
        camera_lost = False
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)
            ready, _, _ = select.select([pipe], [], [], 0.01)
            if ready:
                block = pipe.read(131072)
                if not block:
                    if rclpy.ok():
                        raise RuntimeError('LIMO SSH sensor stream closed')
                    return
                buffer.extend(block)
                while len(buffer) >= PACKET_SIZE.size:
                    headers, data = PACKET_SIZE.unpack_from(buffer)
                    if not 0 < headers <= 4096 or data > 2_000_000:
                        raise ValueError('Invalid LIMO sensor packet size')
                    offset = PACKET_SIZE.size + headers
                    if len(buffer) < offset + data:
                        break
                    header = json.loads(buffer[PACKET_SIZE.size:offset])
                    self.publish_packet(header, bytes(buffer[offset:offset + data]))
                    del buffer[:offset + data]
                    last_packet = monotonic()
            now = monotonic()
            rgbd_missing = self.last_rgbd is not None and now - self.last_rgbd > 1.5
            if rgbd_missing and not camera_lost:
                self.get_logger().warning('RGB-D pairs stopped arriving')
            elif camera_lost and not rgbd_missing:
                self.get_logger().info('RGB-D pairs resumed')
            camera_lost = rgbd_missing
            if now - last_report >= 5:
                self.get_logger().info(f'Relayed scans: {self.scan_count}, odometry: '
                                       f'{self.odom_count}, aligned RGB-D pairs: {self.rgbd_count}')
                last_report = now
            sensors_started = (self.scan_count and (self.camera == 'none' or self.rgbd_count)
                               and (self.control_mode == 'off' or self.odom_count))
            if now - last_packet > 15 or (now - started > 30 and not sensors_started):
                raise RuntimeError('The requested ROS 1 sensors did not start')

    def stop(self):
        if self.process is None:
            return
        if self.process.stdin is not None:
            try:
                self.write_control(0.0, 0.0)
            except BrokenPipeError:
                pass
            self.process.stdin.close()
        self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.process.stdout.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Ros1SensorBridge()
        node.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()
