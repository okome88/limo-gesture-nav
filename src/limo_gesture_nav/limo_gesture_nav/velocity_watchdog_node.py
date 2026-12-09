from math import isfinite
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node


class VelocityWatchdog(Node):
    def __init__(self):
        super().__init__('velocity_watchdog_node')
        self.declare_parameter('output_topic', '/limo/preview/cmd_vel')
        self.output = self.create_publisher(Twist, self.get_parameter('output_topic').value, 1)
        self.create_subscription(Twist, '/cmd_vel_muxed', self.forward, 1)
        self.last_input = None
        self.stopped = True
        self.timer = self.create_timer(0.05, self.watchdog, clock=Clock(
            clock_type=ClockType.STEADY_TIME))

    def forward(self, message):
        self.last_input = monotonic()
        twist = Twist()
        linear, angular = message.linear.x, message.angular.z
        if isfinite(linear) and isfinite(angular):
            twist.linear.x = max(-0.25, min(0.25, linear))
            twist.angular.z = max(-0.8, min(0.8, angular))
        self.stopped = twist.linear.x == 0.0 and twist.angular.z == 0.0
        self.output.publish(twist)

    def watchdog(self):
        # Keep sending zero during the mux's stop-to-navigation handoff. Do not
        # repeat a nonzero sample: a silent producer must still expire.
        if self.stopped or monotonic() - self.last_input > 0.3:
            self.stopped = True
            self.output.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = VelocityWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.output.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
