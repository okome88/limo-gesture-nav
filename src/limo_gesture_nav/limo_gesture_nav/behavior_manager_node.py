import json
from math import atan2, cos, hypot, isfinite, sin
from pathlib import Path
import signal
from time import monotonic

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import BackUp, DriveOnHeading, FollowWaypoints, NavigateToPose, Spin
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from .rear_clearance import (
    BACKUP_DISTANCE, BACKUP_SECONDS, BACKUP_SPEED, RearClearance, corridor_clearance,
)
from .scan_localization import angle_delta, planar_pose, yaw
from .turn_recovery import RETURN_MAX, RETURN_MIN, RETURN_SECONDS, RETURN_SPEED, TURN_MIN_ANGLE, TURN_SECONDS


RETURN_PHASES = ('TURN_BACK', 'RETURN_RECENT')
MOVING = ('PATROL', 'RETURN_HOME', 'MAPPING', 'BACKUP', *RETURN_PHASES)


def validate_pose(pose):
    if (not isinstance(pose, list) or len(pose) != 3
            or any(type(value) not in (int, float) or not isfinite(value) for value in pose)):
        raise ValueError('Every waypoint must be [x, y, yaw] with finite numeric values')
    return [float(value) for value in pose]


class BehaviorManager(Node):
    def __init__(self):
        super().__init__('behavior_manager_node')
        default = Path(get_package_share_directory('limo_gesture_nav')) / 'config/waypoints.yaml'
        self.declare_parameter('waypoints_file', str(default))
        self.declare_parameter('pause_timeout_sec', 60.0)
        self.declare_parameter('sensor_timeout_sec', 0.75)
        self.declare_parameter('require_camera', True)
        self.declare_parameter('require_scan', True)
        self.declare_parameter('require_remote_drive', False)
        self.declare_parameter('mapping_goals', False)
        self.declare_parameter('supervised_exploration', False)
        self.declare_parameter('require_localization', False)
        self.declare_parameter('rear_scan_topic', '')
        self.declare_parameter('turn_return', False)
        self.pause_timeout = self.get_parameter('pause_timeout_sec').value
        self.sensor_timeout = self.get_parameter('sensor_timeout_sec').value
        self.require_camera = self.get_parameter('require_camera').value
        self.require_scan = self.get_parameter('require_scan').value
        self.require_remote_drive = self.get_parameter('require_remote_drive').value
        self.mapping_goals = self.get_parameter('mapping_goals').value
        self.exploration = self.get_parameter('supervised_exploration').value
        self.require_localization = self.get_parameter('require_localization').value
        self.rear_topic = self.get_parameter('rear_scan_topic').value
        self.turn_return = self.get_parameter('turn_return').value
        if not (0 < self.pause_timeout < float('inf') and 0 < self.sensor_timeout <= 1):
            raise ValueError('Invalid pause or sensor timeout')
        with Path(self.get_parameter('waypoints_file').value).open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        self.frame = config['frame_id']
        self.home = validate_pose(config['home'])
        self.patrol = [validate_pose(pose) for pose in config['patrol']]
        if not isinstance(self.frame, str) or not self.frame or not self.patrol:
            raise ValueError('A frame_id and at least one patrol waypoint are required')

        self.state = 'IDLE'
        self.goal_in_flight = False
        self.goal_handle = None
        self.cancel_requested = False
        self.queued = None
        self.hold_until = 0.0
        self.paused_at = monotonic()
        self.waypoint_index = 0
        self.patrol_offset = 0
        self.camera_seen = None
        self.scan_seen = None
        self.drive_seen = None
        self.drive_epoch = None
        self.mapping_pose = None
        self.supervisor_seen = self.localization_seen = None
        self.odom = self.rear_scan = self.backup_start = None
        self.rear_confirmed_until = 0.
        self.rear_wait_reason = None
        self.retreat_required = False
        self.turn_declined = False
        self.return_target = self.return_start = None
        self.return_leases = {}
        self.wait_forward_since = 0.
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel_stop', 1)
        self.nav_pub = self.create_publisher(Twist, '/cmd_vel_nav', 1)
        self.create_subscription(String, '/gesture_cmd', self.on_gesture, 10)
        self.create_subscription(Header, '/gesture_camera_alive', self.on_camera_alive, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_nav_raw', self.on_nav_velocity, 1)
        if self.require_remote_drive:
            self.create_subscription(String, '/limo/control/status', self.on_drive_status, 5)
        if self.mapping_goals:
            self.mapping_state_pub = self.create_publisher(
                String, '/limo/mapping/state',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.mapping_state_pub.publish(String(data=self.state))
            self.create_subscription(PoseStamped, '/limo/mapping/goal', self.on_mapping_goal, 1)
        self.home_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.patrol_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        if self.exploration:
            self.backup_client = ActionClient(self, BackUp, 'backup')
            self.create_subscription(Bool, '/limo/exploration/alive', self.on_supervisor, 5)
            if self.require_localization:
                self.create_subscription(Bool, '/limo/localization/ready', self.on_localization, 5)
            self.create_subscription(String, '/limo/exploration/event', self.on_exploration_event, 10)
            self.create_subscription(Odometry, '/odom', self.on_odom, 5)
            if self.rear_topic or self.turn_return:
                self.rear_tf = Buffer()
                self.rear_listener = TransformListener(self.rear_tf, self)
            if self.rear_topic:
                scan_topic = '/scan' if self.rear_topic == 'auto' else self.rear_topic
                self.create_subscription(LaserScan, scan_topic, self.on_rear, qos_profile_sensor_data)
            if self.rear_topic in ('', 'auto'):
                self.create_service(Trigger, '/limo/exploration/confirm_rear_clear', self.confirm_rear)
            if self.turn_return:
                self.spin_client = ActionClient(self, Spin, 'spin')
                self.forward_client = ActionClient(self, DriveOnHeading, 'drive_on_heading')
                self.create_subscription(Header, '/limo/exploration/return_clear', self.on_return_clear, 5)
                self.create_subscription(PoseStamped, '/limo/exploration/turn_to_return',
                                         lambda m: self.on_return_goal(m, 'TURN_BACK', 'WAIT_REAR'), 2)
                self.create_subscription(PoseStamped, '/limo/exploration/drive_to_return',
                                         lambda m: self.on_return_goal(m, 'RETURN_RECENT', 'WAIT_RETURN'), 2)
        self.timer = self.create_timer(0.05, self.tick, clock=Clock(
            clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('State: IDLE')

    def stamp_is_current(self, stamp):
        stamp_ns = Time.from_msg(stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp_ns
        return stamp_ns > 0 and 0 <= age <= self.sensor_timeout * 1e9

    def on_camera_alive(self, msg):
        if self.stamp_is_current(msg.stamp):
            self.camera_seen = monotonic()

    def on_scan(self, msg):
        if msg.ranges and self.stamp_is_current(msg.header.stamp):
            self.scan_seen = monotonic()

    def on_drive_status(self, msg):
        try:
            status = json.loads(msg.data)
            healthy = (status['mode'] == 'drive' and status['armed'] is True
                       and status['ready'] is True)
            epoch = status['stop_epoch']
        except (TypeError, ValueError, KeyError):
            healthy, epoch = False, None
        interrupted = self.drive_epoch is not None and self.drive_epoch != epoch
        self.drive_epoch = epoch
        self.drive_seen = monotonic() if healthy else None
        if (interrupted or not healthy) and (self.state in MOVING or self.queued):
            self.get_logger().warning('LIMO drive watchdog interrupted the goal')
            self.stop('PAUSED')

    def sensors_ready(self, now):
        return all(
            not required or (seen is not None and now - seen <= self.sensor_timeout)
            for required, seen in (
                (self.require_camera, self.camera_seen), (self.require_scan, self.scan_seen),
                (self.require_remote_drive, self.drive_seen),
                (self.exploration, self.supervisor_seen),
            )
        )

    def on_supervisor(self, msg):
        self.supervisor_seen = monotonic() if msg.data else None

    def on_localization(self, msg):
        self.localization_seen = monotonic() if msg.data else None

    def localization_ready(self, now):
        return (not self.require_localization or self.localization_seen is not None
                and now - self.localization_seen <= self.sensor_timeout)

    def on_odom(self, msg):
        if self.stamp_is_current(msg.header.stamp):
            v = msg.twist.twist
            self.odom = monotonic(), planar_pose(msg.pose.pose), v.linear.x, v.angular.z

    def on_rear(self, msg):
        if not self.stamp_is_current(msg.header.stamp):
            return
        try:
            t = self.rear_tf.lookup_transform('base_link', msg.header.frame_id, Time()).transform
        except TransformException:
            return
        self.rear_scan = monotonic(), msg, (t.translation.x, t.translation.y, yaw(t.rotation))

    def stationary(self, now):
        return (self.odom is not None and now - self.odom[0] < .4
                and abs(self.odom[2]) <= .005 and abs(self.odom[3]) <= .02)

    def confirm_rear(self, _request, response):
        now = monotonic()
        if (self.state != 'WAIT_REAR' or self.goal_in_flight or self.queued
                or not self.stationary(now) or not self.sensors_ready(now)
                or not self.localization_ready(now)):
            response.message = 'The robot must be stationary and waiting for rear clearance.'
        elif self.turn_return and not self.turn_declined:
            response.message = 'The turn is still being evaluated. Rear confirmation is available if it cannot turn.'
        elif self.rear_clearance(now, BACKUP_DISTANCE) == RearClearance.OUTSIDE_SCAN:
            self.rear_confirmed_until = now + BACKUP_SECONDS + 2
            response.success = True
            response.message = 'One short retreat authorized. Keep the rear corridor under supervision.'
        else:
            response.message = 'Check the rear scanner. Manual confirmation is for an unobserved corridor.'
        return response

    def rear_clearance(self, now, distance):
        if not self.rear_topic:
            return RearClearance.OUTSIDE_SCAN
        if self.rear_scan is None or now - self.rear_scan[0] > .4:
            return RearClearance.UNKNOWN
        _, msg, transform = self.rear_scan
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds
        if not 0 <= age <= 400_000_000:
            return RearClearance.UNKNOWN
        return corridor_clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                  msg.range_min, msg.range_max, transform, distance)

    def rear_is_clear(self, now, distance):
        return self.retreat_permitted(self.rear_clearance(now, distance), now)

    def retreat_permitted(self, clearance, now):
        return (clearance == RearClearance.CLEAR
                or (clearance == RearClearance.OUTSIDE_SCAN and self.rear_topic in ('', 'auto')
                    and now < self.rear_confirmed_until))

    def on_return_clear(self, msg):
        phase = msg.frame_id.removesuffix('_BLOCKED')
        expected = {'WAIT_REAR': 'TURN_BACK', 'WAIT_RETURN': 'RETURN_RECENT'}.get(self.state, self.state)
        if phase in RETURN_PHASES and phase == expected and self.stamp_is_current(msg.stamp):
            if phase == msg.frame_id:
                self.return_leases[phase] = monotonic()
            else:
                self.return_leases.pop(phase, None)

    def on_return_goal(self, msg, phase, waiting):
        now = monotonic()
        p = msg.pose.position
        if (self.state != waiting or self.goal_in_flight or self.queued or now < self.hold_until
                or not self.stationary(now) or not self.return_lease(phase, now)
                or msg.header.frame_id != self.frame or not self.stamp_is_current(msg.header.stamp)
                or not all(isfinite(value) for value in (p.x, p.y)) or p.z != 0.):
            return
        if waiting == 'WAIT_REAR' and self.turn_declined:
            return
        target = p.x, p.y
        if phase == 'RETURN_RECENT' and target != self.return_target:
            return
        self.request(phase)
        if self.queued == phase:
            self.return_target = target

    def return_lease(self, phase, now):
        return now - self.return_leases.get(phase, float('-inf')) <= .35

    def return_action(self, state, now):
        if not self.stationary(now) or not self.return_lease(state, now) or self.return_target is None:
            return None
        try:
            transform = self.rear_tf.lookup_transform(self.frame, 'base_link', Time())
        except TransformException:
            return None
        if abs((self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds) > 450_000_000:
            return None
        t = transform.transform
        dx, dy = self.return_target[0] - t.translation.x, self.return_target[1] - t.translation.y
        distance = hypot(dx, dy)
        turn = angle_delta(atan2(dy, dx), yaw(t.rotation))
        if state == 'TURN_BACK' and RETURN_MIN <= distance <= RETURN_MAX and abs(turn) >= TURN_MIN_ANGLE:
            goal = Spin.Goal(target_yaw=turn)
            goal.time_allowance.sec = TURN_SECONDS
            self.return_start = now, self.odom[1], turn
        elif state == 'RETURN_RECENT' and .23 <= distance <= RETURN_MAX + .04 and abs(turn) <= .10:
            goal = DriveOnHeading.Goal(speed=RETURN_SPEED)
            goal.target.x = distance
            goal.time_allowance.sec = RETURN_SECONDS
            self.return_start = now, self.odom[1], distance
        else:
            return None
        return goal

    def return_is_safe(self, now):
        if (not self.return_lease(self.state, now) or self.odom is None or self.return_start is None
                or now - self.odom[0] > .4):
            return False
        started, (x, y, heading), limit = self.return_start
        px, py, angle = self.odom[1]
        dx, dy = px - x, py - y
        vx, wz = self.odom[2:]
        if self.state == 'TURN_BACK':
            return now - started < TURN_SECONDS + .4 and hypot(dx, dy) <= .06 and abs(vx) <= .03 and abs(wz) <= .57
        forward, lateral = cos(heading)*dx + sin(heading)*dy, -sin(heading)*dx + cos(heading)*dy
        return (now - started < RETURN_SECONDS + .4 and -.025 <= forward <= limit + .045
                and abs(lateral) <= .06 and abs(angle_delta(angle, heading)) <= .16
                and -.02 <= vx <= .085 and abs(wz) <= .16)

    def reached_return_goal(self):
        if self.return_start is None or self.odom is None or monotonic() - self.odom[0] > .4:
            return False
        _, (x, y, heading), limit = self.return_start
        px, py, angle = self.odom[1]
        if self.state == 'TURN_BACK':
            return abs(angle_delta(angle, heading + limit)) <= .16 and hypot(px - x, py - y) <= .06
        return abs((px - x)*cos(heading) + (py - y)*sin(heading) - limit) <= .065

    def wait_for_backup(self):
        if self.state == 'WAIT_REAR' and self.turn_declined:
            return
        if self.state == 'TURN_BACK':
            self.rear_scan = None
            self.stop('WAIT_REAR')
        self.queued = None
        self.turn_declined = True
        self.return_target = self.return_start = None
        self.return_leases.clear()
        self.rear_confirmed_until = 0.
        self.get_logger().info('Turn unavailable. Waiting for verified rear clearance.')

    def on_exploration_event(self, msg):
        if ((msg.data == 'OBSTACLE' and self.state in ('IDLE', 'MAPPING'))
                or (msg.data == 'STUCK' and self.state == 'MAPPING')):
            self.rear_confirmed_until = 0.
            self.retreat_required = msg.data == 'STUCK'
            self.stop('WAIT_REAR')
        elif msg.data == 'REPLAN' and self.state == 'MAPPING':
            self.stop('IDLE')
        elif (msg.data == 'TURN_UNAVAILABLE' and self.turn_return
              and self.state in ('WAIT_REAR', 'TURN_BACK')):
            self.wait_for_backup()
        elif (msg.data == 'CLEAR' and self.state == 'WAIT_REAR' and not self.turn_return
              and not self.goal_in_flight and not self.retreat_required):
            self.rear_confirmed_until = 0.
            self.stop('IDLE')
        elif msg.data == 'RESTART' and self.state == 'PAUSED' and not self.goal_in_flight:
            if self.stationary(monotonic()):
                self.set_state('IDLE')

    def set_state(self, state):
        if state != self.state:
            if state != 'WAIT_REAR':
                self.retreat_required = False
                self.rear_wait_reason = None
                self.turn_declined = False
            self.get_logger().info(f'{self.state} -> {state}')
            self.state = state
            if self.mapping_goals:
                self.mapping_state_pub.publish(String(data=state))

    def on_gesture(self, msg):
        command = msg.data
        if self.state == 'LOCKED':
            if command == 'UNLOCK' and not self.mapping_goals:
                self.waypoint_index = 0
                self.set_state('IDLE')
            return
        if command == 'LOCK':
            self.stop('LOCKED')
        elif command == 'STOP':
            self.stop('PAUSED' if self.mapping_goals or self.state in (*MOVING, 'PAUSED')
                      or self.queued else 'IDLE')
        elif self.mapping_goals:
            return
        elif command == 'PATROL' and self.state == 'IDLE':
            self.waypoint_index = 0
            self.request('PATROL')
        elif command == 'RESUME' and self.state == 'PAUSED':
            self.request('PATROL')
        elif command == 'RETURN_HOME' and self.state in ('IDLE', 'PAUSED', 'PATROL'):
            if self.state == 'PATROL':
                self.stop('PAUSED')
            self.request('RETURN_HOME')

    def request(self, state):
        client = self.action_client(state)
        now = monotonic()
        if not self.sensors_ready(now) or not self.localization_ready(now) or not client.server_is_ready():
            self.get_logger().warning(f'{state} ignored: sensors or Nav2 action unavailable')
            return
        self.queued = state

    def action_client(self, state):
        if state == 'PATROL':
            return self.patrol_client
        if state == 'BACKUP':
            return self.backup_client
        if state == 'TURN_BACK':
            return self.spin_client
        if state == 'RETURN_RECENT':
            return self.forward_client
        return self.home_client

    def on_mapping_goal(self, msg):
        position, orientation = msg.pose.position, msg.pose.orientation
        if (self.state != 'IDLE' or self.goal_in_flight or self.queued
                or msg.header.frame_id != self.frame or not self.stamp_is_current(msg.header.stamp)
                or not all(isfinite(value) for value in (position.x, position.y))
                or not 0.99 <= orientation.z ** 2 + orientation.w ** 2 <= 1.01
                or (position.z, orientation.x, orientation.y) != (0.0, 0.0, 0.0)):
            return
        self.request('MAPPING')
        if self.queued == 'MAPPING':
            self.mapping_pose = msg

    def stop(self, state):
        self.queued = None
        if state in ('PAUSED', 'RELOCALIZING', 'LOCKED'):
            self.rear_confirmed_until = 0.
            self.return_target = self.return_start = None
            self.return_leases.clear()
        self.set_state(state)
        self.paused_at = monotonic()
        self.stop_pub.publish(Twist())
        if self.goal_in_flight and not self.cancel_requested:
            self.cancel_requested = True
            if self.goal_handle is not None:
                self.cancel_goal()

    def can_forward(self, now):
        return (self.state in MOVING and self.goal_handle is not None
                and not self.cancel_requested and now >= self.hold_until
                and (self.state not in RETURN_PHASES or self.return_is_safe(now))
                and self.sensors_ready(now) and self.localization_ready(now))

    def backup_is_safe(self, now):
        if self.odom is None or now - self.odom[0] > .4 or self.backup_start is None:
            return False
        started, (x, y, a) = self.backup_start
        px, py, heading = self.odom[1]
        dx, dy = px - x, py - y
        distance = -dx * cos(a) - dy * sin(a)
        return (now - started <= BACKUP_SECONDS + .5 and -.018 <= distance <= .27
                and abs(-dx * sin(a) + dy * cos(a)) < .045 and abs(angle_delta(heading, a)) < .16
                and -.11 < self.odom[2] < .026 and abs(self.odom[3]) < .2
                and self.rear_is_clear(now, max(0., BACKUP_DISTANCE - distance)))

    def on_nav_velocity(self, msg):
        now = monotonic()
        if self.exploration:
            if self.state in RETURN_PHASES:
                if not self.can_forward(now):
                    return
                if self.state == 'TURN_BACK' and abs(msg.linear.x) <= .01 and isfinite(msg.angular.z):
                    command = Twist()
                    command.angular.z = max(-.40, min(.40, msg.angular.z))
                    self.nav_pub.publish(command)
                elif (self.state == 'RETURN_RECENT' and 0. <= msg.linear.x <= .065
                      and abs(msg.angular.z) <= .015):
                    command = Twist()
                    command.linear.x = msg.linear.x
                    self.nav_pub.publish(command)
                return
            if self.state == 'BACKUP':
                if not self.backup_is_safe(now):
                    self.stop('PAUSED')
                    return
                if not -.051 <= msg.linear.x <= 0. or abs(msg.angular.z) > .015:
                    return
            elif msg.linear.x < 0.:
                return
        if self.can_forward(now):
            self.nav_pub.publish(msg)

    def tick(self):
        now = monotonic()
        if (self.state in MOVING or self.queued) and not self.sensors_ready(now):
            self.get_logger().warning('Sensor heartbeat expired')
            self.stop('PAUSED')
        if self.exploration:
            if self.state in RETURN_PHASES and (not self.return_is_safe(now)
                                                or not self.localization_ready(now)):
                self.stop('PAUSED')
            elif self.state == 'WAIT_RETURN' and (now - self.wait_forward_since > 3.
                    or not self.sensors_ready(now) or not self.localization_ready(now)):
                self.stop('PAUSED')
            elif self.state == 'BACKUP' and (not self.backup_is_safe(now)
                                           or not self.localization_ready(now)):
                self.stop('PAUSED')
            elif self.state in ('MAPPING', 'WAIT_REAR') and not self.localization_ready(now):
                self.stop('RELOCALIZING')
            elif (self.state == 'RELOCALIZING' and not self.goal_in_flight
                  and self.localization_ready(now)):
                self.stop('PAUSED')
            elif (self.state == 'WAIT_REAR' and not self.queued and not self.goal_in_flight
                  and (not self.turn_return or self.turn_declined)
                  and now >= self.hold_until and self.stationary(now)):
                clearance = self.rear_clearance(now, BACKUP_DISTANCE)
                if self.retreat_permitted(clearance, now):
                    self.request('BACKUP')
                elif clearance != self.rear_wait_reason:
                    self.rear_wait_reason = clearance
                    self.get_logger().info({
                        RearClearance.OUTSIDE_SCAN: 'WAIT_REAR: rear corridor is outside sensor coverage.',
                        RearClearance.BLOCKED: 'WAIT_REAR: rear corridor is obstructed.',
                        RearClearance.UNKNOWN: 'WAIT_REAR: waiting for valid rear scan data.',
                    }[clearance])
        if (self.state == 'PAUSED' and not self.mapping_goals
                and now - self.paused_at > self.pause_timeout):
            self.queued = None
            self.waypoint_index = 0
            self.set_state('IDLE')
        if self.queued and not self.goal_in_flight and now >= self.hold_until:
            state, self.queued = self.queued, None
            self.send_goal(state)
        if not self.can_forward(now):
            self.stop_pub.publish(Twist())

    def pose(self, coordinates):
        x, y, yaw = coordinates
        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = sin(yaw / 2)
        pose.pose.orientation.w = cos(yaw / 2)
        return pose

    def send_goal(self, state):
        client = self.action_client(state)
        if state == 'PATROL':
            self.patrol_offset = self.waypoint_index
            goal = FollowWaypoints.Goal()
            goal.poses = [self.pose(coords) for coords in self.patrol[self.patrol_offset:]]
            feedback = self.on_patrol_feedback
        elif state == 'BACKUP':
            now = monotonic()
            if (self.state != 'WAIT_REAR' or (self.turn_return and not self.turn_declined)
                    or not self.stationary(now) or not self.rear_is_clear(now, BACKUP_DISTANCE)):
                return
            goal = BackUp.Goal()
            goal.target.x = -BACKUP_DISTANCE
            goal.speed = BACKUP_SPEED
            goal.time_allowance.sec = BACKUP_SECONDS
            self.backup_start = now, self.odom[1]
            feedback = None
        elif state in RETURN_PHASES:
            goal = self.return_action(state, monotonic())
            if goal is None:
                return
            feedback = None
        else:
            goal = NavigateToPose.Goal()
            goal.pose = self.mapping_pose if state == 'MAPPING' else self.pose(self.home)
            feedback = None
        if not client.server_is_ready():
            self.get_logger().warning(f'{state} action became unavailable')
            return
        self.set_state(state)
        self.goal_in_flight = True
        try:
            future = client.send_goal_async(goal, feedback_callback=feedback)
            future.add_done_callback(self.on_goal_response)
        except Exception as error:
            self.action_unknown(error)

    def on_patrol_feedback(self, msg):
        if self.state == 'PATROL' and not self.cancel_requested:
            index = self.patrol_offset + msg.feedback.current_waypoint
            if self.patrol_offset <= index < len(self.patrol):
                self.waypoint_index = index

    def on_goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.goal_finished(False)
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.on_result)
            if self.cancel_requested:
                self.cancel_goal()
        except Exception as error:
            self.action_unknown(error)

    def cancel_goal(self):
        try:
            self.goal_handle.cancel_goal_async().add_done_callback(self.on_cancel_response)
        except Exception as error:
            self.action_unknown(error)

    def on_cancel_response(self, future):
        if not self.goal_in_flight or not self.cancel_requested:
            return
        try:
            if not future.result().goals_canceling:
                self.get_logger().warning('Cancellation unconfirmed. Waiting for the action result.')
        except Exception as error:
            self.get_logger().error(f'Cancellation response failed: {error}')

    def on_result(self, future):
        try:
            result = future.result()
            if result.status not in (
                GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
            ):
                raise ValueError(f'Nav2 action status {result.status} is not terminal')
            success = (result.status == GoalStatus.STATUS_SUCCEEDED
                       and not getattr(result.result, 'missed_waypoints', [])
                       and getattr(result.result, 'error_code', 0) == 0)
            collision_code = getattr(Spin.Result, 'COLLISION_AHEAD', None)
            turn_blocked = (self.state == 'TURN_BACK' and collision_code is not None
                            and getattr(result.result, 'error_code', None) == collision_code)
            self.goal_finished(success, turn_blocked=turn_blocked)
        except Exception as error:
            self.action_unknown(error)

    def goal_finished(self, success, *, turn_blocked=False):
        self.goal_in_flight = self.cancel_requested = False
        self.goal_handle = None
        self.hold_until = monotonic() + 0.35
        self.stop_pub.publish(Twist())
        if turn_blocked and self.state == 'TURN_BACK':
            self.wait_for_backup()
            return
        if self.state in MOVING:
            if self.state == 'BACKUP':
                self.rear_confirmed_until = 0.
            if self.state in RETURN_PHASES:
                success = success and self.reached_return_goal()
            if success and self.state == 'TURN_BACK':
                self.wait_forward_since = monotonic()
                self.return_leases.clear()
                self.set_state('WAIT_RETURN')
                return
            if success:
                self.return_target = self.return_start = None
                self.return_leases.clear()
                self.waypoint_index = 0
                self.set_state('IDLE')
            else:
                self.get_logger().warning('Nav2 rejected or failed the goal')
                self.stop('IDLE' if self.exploration and self.state == 'MAPPING' else 'PAUSED')

    def action_unknown(self, error):
        self.get_logger().error(f'Nav2 action state unknown; motion inhibited: {error}')
        self.cancel_requested = True
        if self.state != 'LOCKED':
            self.stop('PAUSED')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def request_shutdown(_signum, _frame):
        nonlocal stopping
        stopping = True

    handlers = {
        signum: signal.signal(signum, request_shutdown)
        for signum in (signal.SIGINT, signal.SIGTERM)
    }
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = BehaviorManager()
        executor.add_node(node)
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop('LOCKED')
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
