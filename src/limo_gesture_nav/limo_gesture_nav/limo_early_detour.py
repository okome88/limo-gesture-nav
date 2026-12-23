"""Early goal rejection only. No velocity, clearance or motion commands."""
import math
import numpy as np


def lidar_front(x, y):
    # x forward, y left. Two points inside the look-ahead strip.
    return np.count_nonzero((x >= .17) & (x <= .56) & (np.abs(y) <= .20)) >= 2


def depth_front(points):
    # The RGBD node discards depth < 0.40 m. Missing depth is never clearance.
    x, y, z = points.T
    return np.count_nonzero((x > .17) & (x <= .62) & (np.abs(y) <= .20)
                            & (z >= .065) & (z <= .48)) >= 6


def lateral(pose, target):
    x, y, angle = pose
    a = math.atan2(target[1]-y, target[0]-x) - angle
    return math.cos(math.radians(90)) - 1e-6 <= math.cos(a) <= math.cos(math.radians(46))


def safe_prefix(pose, path, sx, sy):
    # Veto a nominal side goal if the path first goes straight towards the blockage.
    x, y, angle = pose
    c, s = math.cos(angle), math.sin(angle)
    prev = (0., 0.)
    observed = np.isfinite(sx) & np.isfinite(sy) & (np.hypot(sx, sy) > .17)
    if not np.any(observed):
        return False
    turned = False
    for px, py in path:
        dx, dy = px-x, py-y
        if not math.isfinite(dx+dy):
            return False
        bx, by = c*dx+s*dy, -s*dx+c*dy
        if math.hypot(bx-prev[0], by-prev[1]) > .12:
            return False
        prev = bx, by
        d = math.hypot(bx, by)
        if d >= .10:
            if bx < -.015 or bx > .71*d:
                return False
            turned = True
        if np.any(observed & (np.hypot(sx-bx, sy-by) < .24)):
            return False
        if d >= .40:
            break
    return turned


class Guard:
    def __init__(self):
        self.last = None
        self.samples = 0
        self.depth = None
        self.until = 0.
        self.attempts = []
        self.sent = None
        self.wait_since = None

    def update(self, now, scan, depth_hit=False):
        t, x, y = scan
        if self.last != t:
            if self.last is None or t - self.last > .35:
                self.samples = 0
            self.last = t
            self.samples = min(2, self.samples+1) if lidar_front(x, y) else 0
        if self.samples >= 2 or depth_hit:
            self.until = now + 1.2
        return now < self.until

    def retry(self, now):
        self.attempts = [t for t in self.attempts if now-t < 30.]
        if len(self.attempts) >= 3:
            return False
        self.attempts.append(now)
        return True


def install(node):
    # Only called when explicitly enabled. Import ROS lazily for offline tests.
    import os
    import yaml
    from pathlib import Path
    from sensor_msgs.msg import PointCloud2
    from rclpy.qos import qos_profile_sensor_data
    from .rgbd_map_node import rotation_from_rpy, OPTICAL_TO_BODY
    cfg = yaml.safe_load(Path(os.environ['LIMO_DETOUR_YAML']).read_text())['limo_rgbd_map']['ros__parameters']
    pose = np.asarray(cfg['camera_pose_xyz_rpy'], dtype=float)
    if cfg.get('use_camera_mount') is not True or pose.shape != (6,) or not np.isfinite(pose).all():
        raise ValueError('Detour needs a measured camera mount in rgbd.yaml')
    rotation = rotation_from_rpy(*pose[3:]) @ OPTICAL_TO_BODY
    guard = Guard()
    node.detour = guard
    node.side_only = False

    def cloud(msg):
        from time import monotonic
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds - stamp)*1e-9
        if (not 0 <= age <= .75 or msg.is_bigendian or msg.height != 1 or msg.point_step != 16
                or msg.width < 50 or len(msg.data) != msg.width*16
                or [(f.name, f.offset, f.datatype) for f in msg.fields[:3]]
                != [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)]):
            return
        if guard.depth and stamp <= guard.depth[0]:
            return
        xyz = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 4)[:, :3]
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if len(xyz) >= 50:
            guard.depth = stamp, monotonic(), depth_front(xyz @ rotation.T + pose[:3])

    node.create_subscription(PointCloud2, '/limo/rgbd/live_points', cloud, qos_profile_sensor_data)
    node.get_logger().info('Early detour enabled: LiDAR + RealSense; existing recovery retained')


def assess(node, now):
    g = node.detour
    if g is None:
        return False
    # Never supersede recovery, an operator stop, or the original near-field check.
    if node.state not in ('MAPPING', 'IDLE') or node.stuck_recovery or node.blocked:
        return False
    d = g.depth
    if (not d or not 0 <= now-d[1] <= .75 or
            not 0 <= node.get_clock().now().nanoseconds-d[0] <= 1100000000):
        node.halt('Detour: fresh RGBD points missing; check /limo/rgbd/live_points')
        return True
    previous = node.side_only
    node.side_only = g.update(now, node.scan, d[2])
    if node.state == 'IDLE':
        g.sent = None
        if not node.side_only:
            g.wait_since = None
        elif g.wait_since is None:
            g.wait_since = now
        elif now - g.wait_since > 15.:
            node.halt('Detour: no verified side path in 15s')
            return True
        if previous != node.side_only and node.pending is None:
            node.path = None
            node.candidates.clear()
        return False
    g.wait_since = None
    if g.sent is not None:
        if now - g.sent > .8:
            node.halt('Detour: goal cancellation not confirmed')
        return True
    if not node.side_only or node.active is None or (not d[2] and g.samples < 2):
        return False
    # A straight attempt is cancelled. A side goal may rotate in place using
    # the existing Nav2 controller, but must not advance into the front strip.
    pose = node.pose()
    if pose is None:
        node.halt('Detour: map transform missing')
        return True
    advancing = (node.odom[3] > .01 or (node.command is not None and
                 now-node.command[0] < .25 and node.command[1] > .01))
    if not advancing and (lateral(pose, node.active[0]) or abs(node.odom[4]) > .04):
        return False
    if not g.retry(now):
        node.halt('Detour: 3 replans in 30s; check the route before restarting')
        return True
    from std_msgs.msg import String
    g.sent = node.event_time = now
    node.get_logger().warning('Detour: front obstacle, requesting REPLAN for a side route')
    node.event.publish(String(data='REPLAN'))
    return True
