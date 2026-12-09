"""LIMO-side velocity watchdog. Runs under the robot's ROS Melodic Python."""

from __future__ import print_function

import ctypes
import json
import math
import os
import select
import signal
import struct
import sys
import time


COMMAND = struct.Struct('!qdd')
STOP = (0.0, 0.0)
TIMEOUT = 0.25


class DriveGate(object):
    def __init__(self, mode):
        if mode not in ('verify', 'drive'):
            raise ValueError('Expected verify or drive')
        self.mode = mode
        self.armed = False
        self.state = 'waiting'
        self.requested = STOP
        self.last_stamp = 0
        self.last_rx = None
        self.stop_epoch = 0

    def stop(self, state):
        if self.armed:
            self.stop_epoch += 1
        self.armed = False
        self.state = state
        self.requested = STOP

    def receive(self, stamp, linear, angular, now, wall_ns, ready):
        self.tick(now, ready)
        if (stamp <= self.last_stamp or not -120000000 <= wall_ns - stamp <= 250000000
                or any(math.isnan(value) or math.isinf(value) for value in (linear, angular))):
            self.stop('invalid')
            return
        self.last_stamp = stamp
        self.last_rx = now
        if not ready:
            self.stop('base_not_ready')
            return
        if (linear, angular) == STOP:
            self.armed = True
            self.state = 'stop'
            self.requested = STOP
        elif self.armed:
            self.state = 'active'
            self.requested = (max(-0.25, min(0.25, linear)), max(-0.8, min(0.8, angular)))

    def tick(self, now, ready):
        if self.armed and not ready:
            self.stop('base_not_ready')
        elif self.armed and now - self.last_rx >= TIMEOUT:
            self.stop('timeout')
        # Verification never passes a nonzero value to the real chassis publisher.
        return self.requested if self.armed and self.mode == 'drive' else STOP


def steady_clock():
    class Timespec(ctypes.Structure):
        _fields_ = [('seconds', ctypes.c_long), ('nanoseconds', ctypes.c_long)]

    clock_gettime = ctypes.CDLL('librt.so.1', use_errno=True).clock_gettime

    def now():
        stamp = Timespec()
        if clock_gettime(1, ctypes.byref(stamp)) != 0:
            raise OSError(ctypes.get_errno(), 'CLOCK_MONOTONIC')
        return stamp.seconds + stamp.nanoseconds / 1e9

    return now


def main():
    import rospy
    from geometry_msgs.msg import Twist
    from limo_base.msg import LimoStatus
    from std_msgs.msg import String

    mode = sys.argv[1]
    gate = DriveGate(mode)
    clock = steady_clock()
    rospy.init_node('limo_remote_drive_guard', disable_signals=True)
    drive = rospy.Publisher('/cmd_vel', Twist, queue_size=1, tcp_nodelay=True)
    status = rospy.Publisher('/limo_bridge/drive_status', String, queue_size=1, tcp_nodelay=True)
    last_base = [None]
    shutdown = [False]

    def chassis(msg):
        last_base[0] = (clock(), msg)

    def request_shutdown(_signum, _frame):
        shutdown[0] = True

    base_sub = rospy.Subscriber('/limo_status', LimoStatus, chassis, queue_size=1)
    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGHUP, request_shutdown)

    def base_ready(now):
        last = last_base[0]
        if last is None or drive.get_num_connections() < 1:
            return False
        received, msg = last
        return (now - received <= 0.8 and msg.vehicle_state == 0 and msg.control_mode == 1
                and msg.motion_mode == 0 and msg.error_code == 0)

    with open(sys.argv[2], 'w') as audit:
        last_report = 0.0
        previous = None

        def publish(now, ready):
            motor = gate.tick(now, ready)
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = motor
            drive.publish(cmd)
            report = (gate.state, gate.armed, ready)
            changed = report != previous
            if changed or now - last_report >= 0.15:
                entry = dict(
                    mode=mode, state=gate.state, armed=gate.armed, ready=ready,
                    stop_epoch=gate.stop_epoch,
                    requested=list(gate.requested), motor=list(motor),
                    stamp=int(time.time() * 1e9),
                    silence_ms=round(1000 * (now - gate.last_rx), 1)
                    if gate.last_rx is not None else None,
                )
                data = json.dumps(entry, separators=(',', ':'))
                status.publish(String(data=data))
                if changed:
                    audit.write(data + '\n')
                    audit.flush()
                return report, now
            return previous, last_report

        data = bytearray()
        input_open = True
        try:
            while not shutdown[0] and not rospy.is_shutdown():
                if input_open:
                    readable, _, _ = select.select([3], [], [], 0.025)
                    if readable:
                        chunk = os.read(3, 4096)
                        if chunk:
                            data.extend(chunk)
                        else:
                            input_open = False
                            del data[:]
                            gate.stop('eof')
                else:
                    time.sleep(0.025)
                now = clock()
                ready = base_ready(now)
                while len(data) >= COMMAND.size:
                    stamp, linear, angular = COMMAND.unpack(bytes(data[:COMMAND.size]))
                    del data[:COMMAND.size]
                    gate.receive(stamp, linear, angular, now, int(time.time() * 1e9), ready)
                previous, last_report = publish(now, ready)
        finally:
            gate.stop('shutdown')
            for _ in range(6):
                previous, last_report = publish(clock(), False)
                time.sleep(0.05)
            base_sub.unregister()
            rospy.signal_shutdown('drive watchdog stopped')


if __name__ == '__main__':
    main()
