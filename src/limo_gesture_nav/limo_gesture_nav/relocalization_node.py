"""Find the robot in a saved map without a previously recorded start position."""

from concurrent.futures import ThreadPoolExecutor
import json
from math import cos, hypot, isfinite, sin, sqrt
from time import monotonic

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, Empty
from tf2_ros import Buffer, TransformException, TransformListener

from .scan_localization import ScanMap, angle_delta, planar_pose, yaw


class Relocalizer(Node):
    def __init__(self):
        super().__init__('limo_relocalization')
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.grid = self.scan = self.odom = self.amcl = self.future = None
        self.pending = None
        self.ready = False
        self.bad_since = None
        self.last_check = 0.0
        self.requested_update = 0.0
        self.amcl_updates = 0
        self.phase = 'waiting'
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/limo/relocalization/hint', self.on_hint, 10)
        self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.state_pub = self.create_publisher(String, '/limo/localization/status', latched)
        self.ready_pub = self.create_publisher(Bool, '/limo/localization/ready', 1)
        self.update = self.create_client(Empty, '/request_nomotion_update')
        self.create_service(Trigger, '/limo/relocalize', self.request)
        self.create_timer(0.1, self.tick)
        self.report('waiting', 'Ready to receive a relocalization request')

    def report(self, state, message, **values):
        self.phase = state
        report = dict(state=state, message=message, **values)
        self.get_logger().info(json.dumps(report))
        self.state_pub.publish(String(data=json.dumps(report)))

    def on_map(self, msg):
        m = msg.info
        if (msg.header.frame_id != 'map' or not m.width or not m.height or m.resolution <= 0
                or abs(yaw(m.origin.orientation)) > .01):
            return
        cells = np.asarray(msg.data, dtype=np.int8).reshape(m.height, m.width)
        if np.any(cells >= 65):
            self.grid = ScanMap(cells, m.resolution, (m.origin.position.x, m.origin.position.y))

    def on_scan(self, msg):
        try:
            tr = self.tf.lookup_transform('base_link', msg.header.frame_id, Time()).transform
        except TransformException:
            return
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        if not -0.1 < age < 0.7:
            return
        ranges = np.asarray(msg.ranges)
        indices = np.flatnonzero(np.isfinite(ranges) & (ranges >= max(.17, msg.range_min))
                                 & (ranges <= min(7.0, msg.range_max)))
        if len(indices) < 32:
            return
        indices = indices[np.linspace(0, len(indices) - 1, min(82, len(indices))).astype(int)]
        theta = msg.angle_min + indices * msg.angle_increment + yaw(tr.rotation)
        rays = ranges[indices, None] * np.column_stack((np.cos(theta), np.sin(theta)))
        offset = np.array((tr.translation.x, tr.translation.y))
        through = np.concatenate((offset + .4 * rays[::2], offset + .72 * rays[::2]))
        self.scan = monotonic(), offset + rays, through, offset

    def on_odom(self, msg):
        v = msg.twist.twist
        self.odom = monotonic(), planar_pose(msg.pose.pose), abs(v.linear.x), abs(v.angular.z)

    def stationary(self, now):
        return self.odom is not None and now - self.odom[0] < .45 and (
            self.odom[2] <= .008 and self.odom[3] <= .025)

    def on_amcl(self, msg):
        if msg.header.frame_id == 'map':
            c = msg.pose.covariance
            self.amcl = monotonic(), planar_pose(msg.pose.pose), (max(c[0], c[7]), c[35])
            self.amcl_updates += 1

    def request(self, _request, response):
        response.success, response.message = self.begin_search(monotonic())
        return response

    def on_hint(self, msg):
        if self.pending is not None or self.future is not None or msg.header.frame_id != 'map':
            return
        pose = planar_pose(msg.pose.pose)
        if all(isfinite(value) for value in pose):
            now = monotonic()
            c = msg.pose.covariance
            limits = max(.22, min(.9, 2.5 * sqrt(max(c[0], c[7], .0)))), (
                max(.16, min(.65, 2.5 * sqrt(max(c[35], .0))))
            )
            self.ready = False
            self.ready_pub.publish(Bool(data=False))
            started, message = self.begin_search(now, (*pose, *limits))
            if not started:
                self.report('uncertain', message)

    def begin_search(self, now, hint=None):
        if self.future is not None or self.pending is not None:
            return False, 'Relocalization already running'
        if not self.stationary(now):
            return False, 'Stop the robot on the floor first'
        if (self.grid is None or self.scan is None or now - self.scan[0] > .5
                or not self.initial_pose.get_subscription_count() or not self.update.service_is_ready()):
            return False, 'Saved map, LiDAR or AMCL is not ready'
        self.ready = False
        self.ready_pub.publish(Bool(data=False))
        self.job_pose = self.odom[1]
        self.hint = hint
        self.future = self.pool.submit(self.grid.search, *self.scan[1:], hint)
        self.report('searching', 'Matching LiDAR around the supplied area' if hint else
                    'Matching LiDAR across the saved map')
        return True, 'Search started. Read /limo/localization/status.'

    def unchanged(self, now):
        if not self.stationary(now):
            return False
        x, y, angle = self.odom[1]
        sx, sy, start = self.job_pose
        return hypot(x - sx, y - sy) < .025 and abs(angle_delta(angle, start)) < .045

    def apply_match(self, match, now):
        if match is not None and self.hint is not None:
            x, y, angle, radius, heading = self.hint
            px, py, pa = match.pose
            if hypot(px - x, py - y) > .90 * radius or abs(angle_delta(pa, angle)) > .90 * heading:
                self.report('uncertain', 'The best LiDAR match is on the edge of the supplied area',
                            match=vars(match))
                return
        if (match is None or match.score < .37 or match.inliers < .45 or match.separation < .035
                or not self.unchanged(now)):
            self.report('uncertain', 'LiDAR match was ambiguous or robot moved', match=(
                vars(match) if match else None))
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        x, y, heading = match.pose
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = sin(heading / 2), cos(heading / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .01
        msg.pose.covariance[35] = .011
        self.pending = match, now, self.amcl_updates
        self.initial_pose.publish(msg)
        self.report('confirming', 'Checking the AMCL estimate', match=vars(match))

    def confirm(self, now):
        match, since, updates = self.pending
        if not self.unchanged(now) or now - since > 6:
            self.pending = None
            self.report('uncertain', 'AMCL did not confirm a stationary match')
            return
        if now - self.requested_update > .35 and self.update.service_is_ready():
            self.update.call_async(Empty.Request())
            self.requested_update = now
        if self.amcl is None or self.amcl_updates < updates + 3 or now - since < .65:
            return
        received, pose, variance = self.amcl
        if now - received > .6 or variance[0] > .065 or variance[1] > .085:
            return
        if hypot(pose[0] - match.pose[0], pose[1] - match.pose[1]) > .24 or abs(
                angle_delta(pose[2], match.pose[2])) > .28:
            return
        if self.hint is not None:
            x, y, angle, radius, heading = self.hint
            if hypot(pose[0] - x, pose[1] - y) > radius or abs(angle_delta(pose[2], angle)) > heading:
                return
        if self.scan is None or now - self.scan[0] > .45:
            return
        score, hits = self.grid.evaluate(np.asarray([pose]), *self.scan[1:3], .15)
        if score[0] < .30 or hits[0] < .41:
            return
        self.pending = None
        self.ready = True
        self.bad_since = None
        self.report('localized', 'AMCL confirmed the pose in the saved map', pose=pose,
                    source='operator_hint' if self.hint else 'global',
                    match=vars(match), scan_inliers=float(hits[0]))

    def monitor_pose(self, now):
        if now - self.last_check < .3:
            return
        self.last_check = now
        if (self.amcl is not None and now - self.amcl[0] > 1.1 and self.update.service_is_ready()
                and now - self.requested_update > .8):
            self.update.call_async(Empty.Request())
            self.requested_update = now
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            transform = None
        good = False
        if transform is not None and self.scan is not None and now - self.scan[0] < .45:
            pose = [[transform.translation.x, transform.translation.y, yaw(transform.rotation)]]
            score, hits = self.grid.evaluate(np.asarray(pose), *self.scan[1:3], .19)
            good = (score[0] >= .22 and hits[0] >= .28 and self.amcl is not None
                    and now - self.amcl[0] < 2.5
                    and self.amcl[2][0] < .15 and self.amcl[2][1] < .20)
        if good:
            self.bad_since = None
        elif self.bad_since is None:
            self.bad_since = now
        elif now - self.bad_since >= 1.8:
            self.ready = False
            self.report('lost', 'Current LiDAR no longer fits the saved map')

    def tick(self):
        now = monotonic()
        if self.future is not None and self.future.done():
            future, self.future = self.future, None
            try:
                self.apply_match(future.result(), now)
            except Exception as exc:
                self.report('uncertain', str(exc))
        if self.pending is not None:
            self.confirm(now)
        if self.ready:
            self.monitor_pose(now)
        self.ready_pub.publish(Bool(data=self.ready))


def main(args=None):
    rclpy.init(args=args)
    node = Relocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()
