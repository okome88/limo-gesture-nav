"""Keep the base in the map when the first scan only sees ahead of the LiDAR."""

from copy import deepcopy
from math import atan2, ceil, cos, floor, hypot, sin

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def pad_grid(message, base, laser):
    info = message.info
    resolution = info.resolution
    pad = ceil(0.30 / resolution)
    origin = info.origin
    rotation = origin.orientation
    yaw = atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
    c, s = cos(yaw), sin(yaw)
    cells = np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width)
    padded = np.pad(cells, pad, constant_values=-1)
    result = OccupancyGrid()
    result.header = message.header
    result.info = deepcopy(info)
    result.info.height, result.info.width = padded.shape
    result.info.origin.position.x -= pad * resolution * (c - s)
    result.info.origin.position.y -= pad * resolution * (s + c)

    # These two points both lie within the actual chassis. Clear just the segment
    # between them, and only cells still marked as unknown.
    span = hypot(laser.x - base.x, laser.y - base.y)
    if span <= 0.18:
        count = max(1, ceil(4 * span / resolution))
        for fraction in np.linspace(0.0, 1.0, count + 1):
            dx = base.x + fraction * (laser.x - base.x) - origin.position.x
            dy = base.y + fraction * (laser.y - base.y) - origin.position.y
            x = floor((c * dx + s * dy) / resolution) + pad
            y = floor((-s * dx + c * dy) / resolution) + pad
            if 0 <= x < result.info.width and 0 <= y < result.info.height:
                if padded[y, x] > 0:
                    break
                if padded[y, x] < 0:
                    padded[y, x] = 0

    result.data = padded.ravel().tolist()
    return result


class SlamMap(Node):
    def __init__(self):
        super().__init__('limo_slam_map')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_output = self.create_publisher(OccupancyGrid, '/map', qos)
        self.create_subscription(OccupancyGrid, '/limo/slam/map_raw', self.receive, qos)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending = None
        self.create_timer(0.1, self.publish)

    def receive(self, message):
        if message.info.width and message.info.height and message.info.resolution > 0:
            self.pending = message

    def publish(self):
        if self.pending is None:
            return
        message = self.pending
        try:
            base = self.buffer.lookup_transform(message.header.frame_id, 'base_link', Time())
            laser = self.buffer.lookup_transform(message.header.frame_id, 'laser_link', Time())
        except TransformException:
            return
        self.map_output.publish(pad_grid(message, base.transform.translation,
                                         laser.transform.translation))
        self.pending = None


def main():
    rclpy.init()
    node = SlamMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
