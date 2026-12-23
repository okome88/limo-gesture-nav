"""Select exploration goals and request recovery through the behavior manager."""

from collections import deque
import os
import json
from math import atan2, cos, hypot, isfinite, pi, sin
from time import monotonic

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .scan_localization import angle_delta, yaw
from .stuck_detection import ProgressMonitor, enters_stalled_corridor
from .turn_recovery import (
    SURVEY_AGE, TURN_RADIUS, SurveyScan, checked_turn_area, clear_return_corridor,
    close_orbbec_object, recent_return_point, surveyed_free,
)


class Explorer(Node):
    def __init__(self):
        super().__init__('limo_exploration')
        self.declare_parameter('require_localization', False)
        self.declare_parameter('turn_return', False)
        self.localization = self.get_parameter('require_localization').value
        self.turn_return = self.get_parameter('turn_return').value
        self.enabled = False
        self.grid = self.odom = self.scan = None
        self.detour = None
        self.side_only = False
        if os.environ.get('LIMO_DETOUR_YAML'):
            if self.turn_return:
                raise ValueError('Use turn_return:=false for the LiDAR + RealSense detour')
            from . import limo_early_detour
            self.detour_api = limo_early_detour
            self.detour_api.install(self)
        self.command = self.odom_pose = None
        self.progress = ProgressMonitor()
        self.stall_sites = []
        self.stuck_recovery = False
        self.return_trail = deque(maxlen=80)
        self.return_views = deque(maxlen=88)
        self.last_return_pose = self.return_scan = self.return_target = self.orbbec = None
        self.turn_radius = TURN_RADIUS
        self.return_declined = self.on_alternate_route = False
        self.return_wait_since = 0.
        self.state = None
        self.fix = self.fix_requested = False
        self.fix_seen = self.fix_retry_at = 0.
        self.path = self.pending = self.active = None
        self.avoid = []
        self.candidates = []
        self.next_plan = 0.
        self.blocked = self.clear = 0
        self.retreat_attempted = False
        self.fast_since = None
        self.travel = 0.
        self.event_time = 0.
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.navigator = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.locate = self.create_client(Trigger, '/limo/relocalize') if self.localization else None
        self.goal_pub = self.create_publisher(PoseStamped, '/limo/mapping/goal', 1)
        self.event = self.create_publisher(String, '/limo/exploration/event', 10)
        self.stop = self.create_publisher(String, '/gesture_cmd', 10)
        self.heartbeat = self.create_publisher(Bool, '/limo/exploration/alive', 2)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(String, '/limo/mapping/state', self.on_state, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_subscription(Twist, '/limo/exploration/drive_command', self.on_command, 1)
        if self.turn_return:
            self.turn_goal = self.create_publisher(PoseStamped, '/limo/exploration/turn_to_return', 2)
            self.return_goal = self.create_publisher(PoseStamped, '/limo/exploration/drive_to_return', 2)
            self.return_clear = self.create_publisher(Header, '/limo/exploration/return_clear', 5)
            self.create_subscription(String, '/limo/perception/front_obstacles', self.on_orbbec, 5)
        if self.localization:
            self.create_subscription(Bool, '/limo/localization/ready', self.on_fix, 5)
        self.create_service(Trigger, '/limo/exploration/start', self.start)
        self.create_service(Trigger, '/limo/exploration/stop', self.request_stop)
        self.create_timer(.1, self.tick)

    def on_fix(self, msg):
        self.fix = msg.data
        self.fix_seen = monotonic()
        if self.fix:
            self.fix_requested = False

    def on_map(self, msg):
        info = msg.info
        if (msg.header.frame_id == 'map' and info.width > 0 and info.height > 0
                and info.resolution > 0 and abs(yaw(info.origin.orientation)) < .01):
            cells = np.asarray(msg.data).reshape(info.height, info.width)
            self.grid = info, cells

    def on_odom(self, msg):
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        if not -.1 < age < .48:
            return
        p, v = msg.pose.pose.position, msg.twist.twist
        if self.odom is not None:
            step = hypot(p.x - self.odom[1], p.y - self.odom[2])
            if step < .15:
                self.travel += step
        self.odom = monotonic(), p.x, p.y, v.linear.x, v.angular.z
        self.odom_pose = p.x, p.y, yaw(msg.pose.pose.orientation)
        if not (-.035 < v.linear.x < .14 and abs(v.angular.z) < .49):
            if self.fast_since is None:
                self.fast_since = monotonic()
        else:
            self.fast_since = None

    def on_command(self, msg):
        self.command = monotonic(), msg.linear.x, msg.angular.z

    def on_scan(self, msg):
        try:
            t = self.tf.lookup_transform('base_link', msg.header.frame_id, Time()).transform
        except TransformException:
            return
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        if not -.1 < age < .65:
            return
        values = np.asarray(msg.ranges)
        valid = np.flatnonzero(np.isfinite(values) & (values >= msg.range_min)
                               & (values <= msg.range_max))
        if len(valid) < 12:
            return
        angles = msg.angle_min + valid * msg.angle_increment + yaw(t.rotation)
        x = t.translation.x + values[valid] * np.cos(angles)
        y = t.translation.y + values[valid] * np.sin(angles)
        close = np.count_nonzero((x >= .17) & (x <= .29) & (np.abs(y) <= .15)) >= 2
        self.blocked = self.blocked + 1 if close else 0
        self.clear = self.clear + 1 if not close else 0
        if self.clear >= 7:
            self.retreat_attempted = False
        self.scan = monotonic(), x, y
        if self.turn_return:
            self.return_scan = msg, values

    def on_orbbec(self, msg):
        try:
            sample = json.loads(msg.data)
            stamp = int(sample['stamp_ns'])
            if not isinstance(sample['detections'], list):
                raise ValueError('detections must be a list')
            blocked = close_orbbec_object(sample['detections'])
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
            self.orbbec = None
            return
        if 0 <= self.get_clock().now().nanoseconds - stamp <= 650_000_000:
            self.orbbec = stamp, blocked

    def orbbec_fresh(self):
        return (self.orbbec is not None
                and 0 <= self.get_clock().now().nanoseconds - self.orbbec[0] <= 650_000_000)

    def orbbec_clear(self):
        return self.orbbec_fresh() and not self.orbbec[1]

    def on_state(self, msg):
        state = msg.data
        if state != self.state:
            self.progress.reset()
            if state in ('PAUSED', 'LOCKED'):
                self.enabled = False
                self.stuck_recovery = False
                self.reset_return_trail()
            if self.state == 'MAPPING' and state != 'MAPPING' and self.active:
                self.on_alternate_route = False
                self.avoid.append(self.active[0][:2])
                self.avoid = self.avoid[-30:]
                self.active = None
                self.pending = None
                self.candidates.clear()
                self.next_plan = monotonic() + .55
            if state in ('WAIT_REAR', 'BACKUP', 'RELOCALIZING'):
                self.pending = None
            if state != 'IDLE':
                self.path = None
            if state == 'BACKUP':
                self.retreat_attempted = True
            elif self.state == 'BACKUP' and state == 'IDLE':
                self.next_plan = monotonic() + .55
                self.reset_return_trail()
                self.on_alternate_route = self.turn_return
            elif self.state == 'RETURN_RECENT' and state == 'IDLE':
                self.next_plan = monotonic() + .55
                self.reset_return_trail()
                self.on_alternate_route = True
            if state in ('IDLE', 'RELOCALIZING'):
                self.stuck_recovery = False
            if state == 'RELOCALIZING':
                self.reset_return_trail()
            if state == 'WAIT_REAR':
                if self.state == 'TURN_BACK':
                    self.return_declined = True
                detail = ('Stopped. Checking turn clearance and the recent approach.'
                          if self.turn_return and not self.return_declined
                          else 'Waiting for live rear clearance or operator confirmation.')
                self.get_logger().warning(detail)
                self.return_wait_since = monotonic()
            if state == 'WAIT_RETURN':
                self.return_wait_since = monotonic()
        self.state = state

    def start(self, _request, response):
        if self.state == 'WAIT_REAR':
            detail = ('Stopped while checking if a turn is possible.' if self.turn_return and not self.return_declined
                      else 'Waiting for rear clearance before retreat.')
        elif self.state in ('MAPPING', 'BACKUP', 'TURN_BACK', 'WAIT_RETURN', 'RETURN_RECENT') and self.enabled:
            unavailable = self.nav2_unavailable()
            response.success = not unavailable
            detail = unavailable or 'Exploration is already active.'
        elif self.state not in ('IDLE', 'RELOCALIZING', 'PAUSED'):
            detail = 'Exploration requires the behavior manager to be available and stopped.'
        elif not (detail := self.nav2_unavailable()):
            self.enabled = response.success = True
            self.fix_requested = False
            self.avoid.clear()
            if self.detour is not None:
                self.detour.sent = self.detour.wait_since = None
                self.side_only = False
            self.candidates.clear()
            self.reset_return_trail()
            self.next_plan = monotonic()
            detail = 'Exploration enabled. Waiting for a valid pose and clear route.'
        response.message = f'State {self.state or "UNKNOWN"}. {detail}'
        return response

    def nav2_unavailable(self):
        if not self.planner.server_is_ready():
            return 'Nav2 path planner is unavailable (compute_path_to_pose).'
        if not self.navigator.server_is_ready():
            return 'Nav2 navigator is unavailable (navigate_to_pose).'
        return ''

    def request_stop(self, _request, response):
        self.halt('Operator stopped exploration')
        response.success = True
        return response

    def halt(self, message):
        self.enabled = False
        self.stop.publish(String(data='STOP'))
        self.heartbeat.publish(Bool(data=False))
        self.get_logger().warning(message)

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, yaw(t.rotation)

    def goal_options(self, pose):
        info, cells = self.grid
        x, y, angle = pose
        origin, step = info.origin.position, info.resolution
        obstacles = cv2.distanceTransform((cells < 65).astype(np.uint8),
                                          cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * step
        frontier = cv2.blur((cells < 0).astype(np.float32), (21, 21))
        options = []
        for distance in (.45, .68, .9, 1.15):
            for offset in (0, 25, -25, 50, -50, 75, -75, 105, -105, 135, -135, 170):
                direction = angle + offset * pi / 180
                tx, ty = x + distance * cos(direction), y + distance * sin(direction)
                c, r = int((tx - origin.x) // step), int((ty - origin.y) // step)
                if (not 0 <= r < info.height or not 0 <= c < info.width
                        or cells[r, c] != 0 or obstacles[r, c] < .255
                        or any(hypot(tx - a, ty - b) < .29 for a, b in self.avoid)):
                    continue
                score = 2.4 * frontier[r, c] + .8 * distance - abs(offset) / 140
                options.append((score, (tx, ty, direction)))
        if self.side_only:
            options = [(score, p) for score, p in options if self.detour_api.lateral(pose, p)]
        options.sort(reverse=True)
        return [p for _, p in options[:18]]

    def make_goal(self, coords):
        x, y, theta = coords
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = sin(theta / 2), cos(theta / 2)
        return msg

    def dispatch_plan(self, coords):
        goal = self.make_goal(coords)
        req = ComputePathToPose.Goal(goal=goal, planner_id='GridBased')
        self.path = coords, monotonic(), self.planner.send_goal_async(req), None

    def poll_plan(self, now, pose):
        coords, since, future, handle = self.path
        if now - since >= 4.:
            if handle is not None:
                handle.cancel_goal_async()
            self.path = None
            return
        if not future.done():
            return
        if handle is None:
            accepted = future.result()
            self.path = (coords, since, accepted.get_result_async(), accepted) if (
                accepted and accepted.accepted) else None
            return
        self.path = None
        outcome = future.result()
        if outcome is None or outcome.status != GoalStatus.STATUS_SUCCEEDED:
            return
        points = [msg.pose.position for msg in outcome.result.path.poses]
        if len(points) < 2 or hypot(points[-1].x - coords[0], points[-1].y - coords[1]) > .12:
            return
        length = sum(hypot(b.x - a.x, b.y - a.y) for a, b in zip(points, points[1:]))
        if not .24 <= length <= 2.15:
            return
        path = [(point.x, point.y) for point in points]
        if any(enters_stalled_corridor(path, site) for site in self.stall_sites):
            return
        _, sx, sy = self.scan
        x, y, heading = pose
        observed = np.hypot(sx, sy) > .17
        for point in points:
            dx, dy = point.x - x, point.y - y
            if hypot(dx, dy) > .31:
                break
            bx, by = cos(heading) * dx + sin(heading) * dy, -sin(heading) * dx + cos(heading) * dy
            if np.any(observed & (np.hypot(sx - bx, sy - by) < .22)):
                return
        if self.side_only and not (
                self.detour_api.lateral(pose, coords)
                and self.detour_api.safe_prefix(pose, path, sx, sy)):
            return
        self.goal_pub.publish(self.make_goal(coords))
        self.pending = now
        self.active = coords, now, self.travel, length
        self.get_logger().info(f'Exploration goal {coords[0]:.2f}, {coords[1]:.2f}; planned {length:.2f} m')

    def check_forward_progress(self, now):
        reason = self.progress.observe(now, self.command, self.odom_pose, self.scan)
        if reason:
            pose = self.pose()
            if pose is None:
                self.halt(f'Stalled with no map pose: {reason}')
                return True
            self.stall_sites.append(pose)
            self.turn_radius = TURN_RADIUS + (.08 if reason.startswith('LiDAR scene') else 0.)
            self.stuck_recovery = True
            self.get_logger().warning(f'Forward stall: {reason}')
            self.event.publish(String(data='STUCK'))
            return True
        if (self.stall_sites and self.command and now - self.command[0] <= .25
                and self.command[1] > 0.):
            # The controller can replan after goal acceptance. Check that its
            # current heading will not drive the robot back into the stall.
            pose = self.pose()
            if pose is None:
                self.halt('Map pose unavailable near a previously stalled route')
                return True
            x, y, heading = pose
            ahead = x + .10 * cos(heading), y + .10 * sin(heading)
            if any(enters_stalled_corridor([(x, y), ahead], site) for site in self.stall_sites):
                self.get_logger().warning('Replanning to avoid a previously stalled route')
                self.event.publish(String(data='REPLAN'))
                return True
        return False

    def reset_return_trail(self):
        self.return_trail.clear()
        self.return_views.clear()
        self.last_return_pose = self.return_target = None
        self.return_declined = self.on_alternate_route = False
        self.turn_radius = TURN_RADIUS

    def observe_return_space(self, now):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        if abs((self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds) > 450_000_000:
            return None
        t = t.transform
        pose = t.translation.x, t.translation.y, yaw(t.rotation)
        if not all(isfinite(value) for value in pose):
            return None
        if self.last_return_pose is not None:
            x, y, angle = self.last_return_pose
            if hypot(pose[0] - x, pose[1] - y) > .12 or abs(angle_delta(pose[2], angle)) > .33:
                self.reset_return_trail()
                return None
        self.last_return_pose = pose
        while self.return_trail and now - self.return_trail[0][0] > SURVEY_AGE:
            self.return_trail.popleft()
        while self.return_views and now - self.return_views[0].seen > SURVEY_AGE:
            self.return_views.popleft()
        if self.state == 'MAPPING' and self.odom[3] >= .022 and abs(self.odom[4]) <= .18:
            if not self.return_trail or hypot(pose[0] - self.return_trail[-1][1][0],
                                              pose[1] - self.return_trail[-1][1][1]) >= .025:
                self.return_trail.append((now, pose[:2]))
        if self.return_scan is not None and (not self.return_views or self.scan[0] > self.return_views[-1].seen):
            msg, ranges = self.return_scan
            geometry = msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max
            if all(isfinite(v) for v in geometry) and abs(msg.angle_increment) > 1e-6:
                try:
                    sensor = self.tf.lookup_transform('map', msg.header.frame_id,
                                                      Time.from_msg(msg.header.stamp)).transform
                    self.return_views.append(SurveyScan(self.scan[0], (sensor.translation.x, sensor.translation.y,
                                                                      yaw(sensor.rotation)), *geometry, ranges))
                except TransformException:
                    pass
        return pose

    def publish_return_clear(self, phase, clear=True):
        label = phase if clear else f'{phase}_BLOCKED'
        self.return_clear.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id=label))

    def report_turn_unavailable(self, pose):
        if not self.return_declined:
            if pose is not None and self.return_target is None and not self.stuck_recovery:
                self.stall_sites.append(pose)
            self.get_logger().warning('Turn unavailable. Waiting for a verified short retreat.')
            self.return_declined = True
        self.event.publish(String(data='TURN_UNAVAILABLE'))

    def check_return(self, now, pose):
        if self.state == 'WAIT_REAR':
            if self.return_declined:
                self.report_turn_unavailable(pose)
                return
            if abs(self.odom[3]) > .005 or abs(self.odom[4]) > .02:
                return
            target = recent_return_point([p for _, p in self.return_trail], pose) if pose is not None else None
            area = (checked_turn_area(self.grid, pose, self.scan, self.turn_radius)
                    if target is not None and self.grid is not None and self.orbbec_clear() else None)
            if area is None or not surveyed_free(self.return_views, area):
                self.publish_return_clear('TURN_BACK', clear=False)
                if now - self.return_wait_since > 1.:
                    self.report_turn_unavailable(pose)
                return
            if now - self.return_wait_since > 2.5:
                self.report_turn_unavailable(pose)
                return
            if self.return_target is None and not self.stuck_recovery:
                self.stall_sites.append(pose)
            self.return_target = target
            self.publish_return_clear('TURN_BACK')
            self.turn_goal.publish(self.make_goal((*target, 0.)))
            return
        if pose is None or self.grid is None or self.return_target is None:
            self.halt('Turn/return stopped: map pose or return target is unavailable')
            return
        if self.state == 'TURN_BACK':
            if not self.orbbec_fresh():
                self.halt('Turn stopped: Orbbec data lost during motion')
            elif (self.return_declined or not self.orbbec_clear()
                  or checked_turn_area(self.grid, pose, self.scan, self.turn_radius) is None):
                self.report_turn_unavailable(pose)
            else:
                self.publish_return_clear('TURN_BACK')
            return
        view = self.return_views[-1] if self.return_views else None
        clear = (self.orbbec_clear() and view is not None and now - view.seen <= .34
                 and view.seen >= self.return_wait_since
                 and clear_return_corridor(self.grid, pose, self.return_target, self.scan, view))
        if self.state == 'WAIT_RETURN':
            if clear and abs(self.odom[3]) <= .005 and abs(self.odom[4]) <= .02:
                self.publish_return_clear('RETURN_RECENT')
                self.return_goal.publish(self.make_goal((*self.return_target, 0.)))
            else:
                self.publish_return_clear('RETURN_RECENT', clear=False)
                if now - self.return_wait_since > 2.:
                    self.halt('Return stopped: the post-turn forward corridor could not be verified')
        elif not clear:
            self.halt('Return stopped: forward clearance lost')
        elif reason := self.progress.observe(now, self.command, self.odom_pose, self.scan):
            self.halt(f'Return stalled: {reason}')
        else:
            self.publish_return_clear('RETURN_RECENT')

    def tick(self):
        now = monotonic()
        healthy = (self.scan is not None and self.odom is not None
                   and now - min(self.scan[0], self.odom[0]) <= .48)
        self.heartbeat.publish(Bool(data=bool(self.enabled and healthy)))
        if not self.enabled or not healthy:
            self.progress.reset()
            return
        if detail := self.nav2_unavailable():
            self.halt(detail)
            return
        if self.state == 'PAUSED':
            self.event.publish(String(data='RESTART'))
            return
        if self.detour is not None and self.state == 'IDLE' and self.detour_api.assess(self, now):
            return
        if self.turn_return:
            recovery_pose = self.observe_return_space(now)
            if self.state in ('WAIT_REAR', 'TURN_BACK', 'WAIT_RETURN', 'RETURN_RECENT'):
                self.check_return(now, recovery_pose)
                return
        if self.state == 'MAPPING':
            self.pending = None
            vx, wz = self.odom[3:]
            if (vx > .18 or vx < -.06 or abs(wz) > .66
                    or self.fast_since is not None and now - self.fast_since > .10):
                self.halt('Measured speed outside exploration limits')
                return
            if (self.on_alternate_route and self.command is not None and now - self.command[0] < .25
                    and self.command[1] > .015 and not self.orbbec_clear()):
                self.halt('Alternate exploration stopped: close visual obstacle or Orbbec feed missing')
                return
            if self.detour is not None and self.detour_api.assess(self, now):
                return
            if now - self.event_time > .35:
                if self.stuck_recovery:
                    self.event.publish(String(data='STUCK'))
                    self.event_time = now
                elif self.blocked >= 2:
                    self.progress.reset()
                    self.event.publish(String(data='OBSTACLE'))
                    self.event_time = now
                elif self.check_forward_progress(now):
                    self.event_time = now
                elif self.active:
                    _, since, travelled, length = self.active
                    if now - since > 16. + length / .035 or self.travel - travelled > .28 + 1.45 * length:
                        self.event.publish(String(data='REPLAN'))
                        self.event_time = now
            return
        if self.state == 'BACKUP':
            reason = self.progress.observe(now, self.command, self.odom_pose, self.scan, direction=-1)
            if reason:
                self.halt(f'Retreat stalled: {reason}')
            return
        if self.state == 'WAIT_REAR' and self.clear >= 7:
            if not self.stuck_recovery:
                self.event.publish(String(data='CLEAR'))
            return
        if self.state not in ('IDLE', 'RELOCALIZING'):
            return
        if self.localization and (not self.fix or now - self.fix_seen > .5):
            if now >= self.fix_retry_at:
                self.fix_requested = False
            if (not self.fix_requested and abs(self.odom[3]) < .005 and abs(self.odom[4]) < .02
                    and self.locate.service_is_ready()):
                self.fix_requested = True
                self.fix_retry_at = now + 12.
                self.locate.call_async(Trigger.Request()).add_done_callback(self.on_locate_reply)
            return
        if self.state != 'IDLE' or self.grid is None:
            return
        if self.blocked >= 2 and now - self.event_time > .35:
            if now < self.next_plan:
                return
            if self.retreat_attempted:
                self.halt('Front corridor is still blocked after one retreat')
                return
            self.candidates.clear()
            self.path = None
            self.event.publish(String(data='OBSTACLE'))
            self.event_time = now
            return
        if self.pending is not None:
            if now - self.pending < 2.5:
                return
            self.avoid.append(self.active[0][:2])
            self.pending = self.active = None
        pose = self.pose()
        if pose is None:
            return
        if self.path:
            try:
                self.poll_plan(now, pose)
            except Exception as exc:
                self.get_logger().warning(f'Path check failed: {exc}')
                self.path = None
        elif self.candidates:
            self.dispatch_plan(self.candidates.pop(0))
        elif now >= self.next_plan:
            self.candidates = self.goal_options(pose)
            self.next_plan = now + 2.

    def on_locate_reply(self, future):
        try:
            if not future.result().success:
                self.fix_requested = False
        except Exception:
            self.fix_requested = False


def main(args=None):
    rclpy.init(args=args)
    node = Explorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
