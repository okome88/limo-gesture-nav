"""Read-only diagnostic. No goal or velocity publishers."""
import os
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_msgs.msg import LaserScan
from limo_gesture_nav.scan_localization import yaw
from limo_gesture_nav import limo_early_detour as d


class Preview(Node):
    def __init__(self):
        super().__init__('limo_detour_preview')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.scan = None
        d.install(self)
        self.create_subscription(LaserScan, '/scan', self.laser, qos_profile_sensor_data)
        self.create_timer(.5, self.report)

    def laser(self, msg):
        try:
            t = self.tf.lookup_transform('base_link', msg.header.frame_id, Time()).transform
        except TransformException:
            return
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        a = np.asarray(msg.ranges)
        k = np.flatnonzero(np.isfinite(a) & (a >= msg.range_min) & (a <= msg.range_max))
        if len(k) < 12 or not -.1 < age < .65:
            return
        angles = msg.angle_min + k*msg.angle_increment + yaw(t.rotation)
        self.scan = (time.monotonic(), t.translation.x + a[k]*np.cos(angles),
                     t.translation.y + a[k]*np.sin(angles))
        self.detour.update(self.scan[0], self.scan)

    def report(self):
        now = time.monotonic()
        dep = self.detour.depth
        scan = '?' if not self.scan or now-self.scan[0] > .48 else self.detour.samples >= 2
        depth = '?' if not dep or now-dep[1] > .75 or not 0 <= self.get_clock().now().nanoseconds-dep[0] <= 1100000000 else dep[2]
        print(f'Front detection | LiDAR={scan} RealSense={depth}', flush=True)


if __name__ == '__main__':
    os.environ['LIMO_DETOUR_YAML'] = str(Path('config.local/rgbd.yaml').resolve())
    rclpy.init()
    node = Preview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
