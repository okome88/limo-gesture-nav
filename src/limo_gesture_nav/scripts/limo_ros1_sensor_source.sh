#!/usr/bin/env bash
set -e

source /opt/ros/melodic/setup.bash >&2
source "$HOME/agilex_ws/devel/setup.bash" >&2
camera=${1:-orbbec}
control=${2:-off}
case "$control" in
    off) ;;
    verify|drive) exec 3<&0 ;;
    *) echo 'Unknown LIMO control mode' >&2; exit 2 ;;
esac
if [[ ! -c /dev/ydlidar ]]; then
    echo 'Expected the LIMO LiDAR device at /dev/ydlidar' >&2
    exit 1
fi
umask 077
mkdir -p "$HOME/.cache/limo-control"
exec 9>"$HOME/.cache/limo-control/session.lock"
if ! flock -n 9; then
    echo 'A LIMO bridge session is already using the sensors' >&2
    exit 1
fi

scratch=$(mktemp -d /tmp/limo-ros1-bridge.XXXXXXXX)
export ROS_HOME="$scratch"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
port=$(python -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1])')
export ROS_MASTER_URI="http://127.0.0.1:$port"

cleanup() {
    local code=$?
    trap - EXIT
    if [[ -n "${guard_pid:-}" ]]; then
        kill -TERM "$guard_pid" 2>/dev/null || :
        wait "$guard_pid" 2>/dev/null || :
    fi
    for process in "${camera_pid:-}" "${lidar_pid:-}"; do
        if [[ -n "$process" ]]; then kill -INT "$process" 2>/dev/null || :; fi
    done
    for process in "${camera_pid:-}" "${lidar_pid:-}"; do
        if [[ -n "$process" ]]; then wait "$process" 2>/dev/null || :; fi
    done
    if [[ -n "${core_pid:-}" ]]; then
        kill -INT "$core_pid" 2>/dev/null || :
        wait "$core_pid" 2>/dev/null || :
    fi
    if [[ "$code" != 0 ]]; then
        for log in "$scratch/core.log" "$scratch/lidar.log" "$scratch/camera.log" "$scratch/guard.log"; do
            if [[ -f "$log" ]]; then tail -16 "$log" >&2; fi
        done
    fi
    rm -rf -- "$scratch"
}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM

roscore -p "$port" >"$scratch/core.log" 2>&1 &
core_pid=$!
for _ in $(seq 1 12); do
    if timeout 2 rosparam get /rosdistro >/dev/null 2>&1; then break; fi
    sleep 0.5
done
timeout 2 rosparam get /rosdistro >&2

if [[ "$control" == off ]]; then
    roslaunch ydlidar_ros X2L.launch >"$scratch/lidar.log" 2>&1 &
else
    if pgrep -x limo_base_node >/dev/null || fuser /dev/ttyTHS1 >/dev/null 2>&1; then
        echo 'The LIMO chassis port is already in use' >&2
        exit 1
    fi
    audit=$(mktemp --suffix=.jsonl "$HOME/.cache/limo-control/$control.XXXXXXXX")
    echo "LIMO control audit: $audit" >&2
    cat >"$scratch/guard.py" <<'LIMO_DRIVE_GUARD'
__LIMO_DRIVE_GUARD_SOURCE__
LIMO_DRIVE_GUARD
    python "$scratch/guard.py" "$control" "$audit" >"$scratch/guard.log" 2>&1 &
    guard_pid=$!
    exec 3<&-
    roslaunch limo_bringup limo_start.launch port_name:=ttyTHS1 use_mcnamu:=false \
        pub_odom_tf:=true >"$scratch/lidar.log" 2>&1 &
fi
lidar_pid=$!
case "$camera" in
    orbbec)
        roslaunch astra_camera dabai_u3.launch publish_tf:=false depth_registration:=true \
            >"$scratch/camera.log" 2>&1 &
        camera_pid=$!
        ;;
    realsense)
        "$HOME/.local/libexec/limo-realsense-camera" >"$scratch/camera.log" 2>&1 &
        camera_pid=$!
        ;;
    none) ;;
    *) echo 'Unknown LIMO RGB-D source' >&2; exit 2 ;;
esac
export LIMO_ROS1_SENSOR_PIDS="$lidar_pid ${camera_pid:-} ${guard_pid:-}"
export LIMO_ROS1_CAMERA="$camera" LIMO_ROS1_CONTROL="$control"

python - <<'PY'
from __future__ import print_function

import errno
import json
import os
import struct
import threading
import zlib

# Reserve SSH stdout for the stream, including when libraries write to stdout.
wire = os.fdopen(os.dup(1), 'wb', 0)
os.dup2(2, 1)

import message_filters
import rospy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan

pending = {}
condition = threading.Condition()
last_color_stamp = 0
PAIR_INTERVAL_NS = 100000000


def remember_scan(message):
    with condition:
        pending['scan'] = message
        condition.notify()


def remember_odom(message):
    with condition:
        pending['odom'] = message
        condition.notify()


def remember_status(message):
    with condition:
        pending['drive_status'] = message
        condition.notify()


static_children = ('laser_link', 'camera_link', 'imu_link')
seen_static = set()


def remember_tf(message):
    with condition:
        for tf in message.transforms:
            parent = tf.header.frame_id.lstrip('/')
            child = tf.child_frame_id.lstrip('/')
            if (parent, child) == ('odom', 'base_link'):
                pending['tf_odom'] = tf
            elif parent == 'base_link' and child in static_children and child not in seen_static:
                pending['tf_' + child] = tf
                seen_static.add(child)
        condition.notify()


def remember_pair(color, depth):
    global last_color_stamp
    color_stamp = color.header.stamp.to_nsec()
    if color_stamp < last_color_stamp + PAIR_INTERVAL_NS:
        return
    last_color_stamp = color_stamp
    with condition:
        pending['rgbd'] = (color, depth)
        condition.notify()


def remember_camera_info(info):
    with condition:
        pending['camera_info'] = info
        condition.notify()


def send(header, payload=b''):
    meta = json.dumps(header, separators=(',', ':')).encode('utf-8')
    wire.write(struct.pack('!II', len(meta), len(payload)) + meta + payload)


def scan_packet(message):
    ranges = message.ranges
    intensities = message.intensities
    fields = ('angle_min', 'angle_max', 'angle_increment', 'time_increment', 'scan_time',
              'range_min', 'range_max')
    header = {name: getattr(message, name) for name in fields}
    header.update(kind='scan', stamp=message.header.stamp.to_nsec(), frame=message.header.frame_id,
                  range_count=len(ranges), intensity_count=len(intensities))
    values = tuple(ranges) + tuple(intensities)
    send(header, struct.pack('<{}f'.format(len(values)), *values))


def pair_packet(pair):
    color, depth = pair
    if depth.encoding != '16UC1':
        raise ValueError('Expected 16UC1 registered depth, got ' + depth.encoding)
    send(dict(
        kind='rgbd', color_stamp=color.header.stamp.to_nsec(),
        depth_stamp=depth.header.stamp.to_nsec(), color_frame=color.header.frame_id,
        depth_frame=depth.header.frame_id, width=depth.width, height=depth.height,
        step=depth.step, bigendian=bool(depth.is_bigendian), color_bytes=len(color.data),
    ), color.data + zlib.compress(depth.data, 1))


def xyz(vector):
    return [vector.x, vector.y, vector.z]


def quat(vector):
    return xyz(vector) + [vector.w]


def odom_packet(msg):
    send(dict(kind='odom', stamp=msg.header.stamp.to_nsec(),
              frame=msg.header.frame_id.lstrip('/'), child=msg.child_frame_id.lstrip('/'),
              position=xyz(msg.pose.pose.position), orientation=quat(msg.pose.pose.orientation),
              linear=xyz(msg.twist.twist.linear), angular=xyz(msg.twist.twist.angular),
              pose_covariance=list(msg.pose.covariance), twist_covariance=list(msg.twist.covariance)))


def tf_packet(msg, static):
    send(dict(kind='tf', static=static, stamp=msg.header.stamp.to_nsec(),
              frame=msg.header.frame_id.lstrip('/'), child=msg.child_frame_id.lstrip('/'),
              translation=xyz(msg.transform.translation), rotation=quat(msg.transform.rotation)))


rospy.init_node('limo_ros1_sensor_source', disable_signals=True)
subscriptions = [rospy.Subscriber('/scan', LaserScan, remember_scan, queue_size=1)]
if os.environ['LIMO_ROS1_CONTROL'] != 'off':
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    subscriptions += [rospy.Subscriber('/odom', Odometry, remember_odom, queue_size=1),
                      rospy.Subscriber('/tf', TFMessage, remember_tf, queue_size=10),
                      rospy.Subscriber('/limo_bridge/drive_status', String, remember_status,
                                       queue_size=1)]
if os.environ['LIMO_ROS1_CAMERA'] != 'none':
    color = message_filters.Subscriber('/camera/rgb/image_raw/compressed', CompressedImage,
                                       queue_size=1, buff_size=2**21)
    depth = message_filters.Subscriber('/camera/depth/image_raw', Image,
                                       queue_size=1, buff_size=2**22)
    matcher = message_filters.ApproximateTimeSynchronizer([color, depth], 6, 0.055)
    matcher.registerCallback(remember_pair)
    if os.environ['LIMO_ROS1_CAMERA'] == 'realsense':
        subscriptions.append(rospy.Subscriber('/camera/rgb/camera_info', CameraInfo,
                                              remember_camera_info, queue_size=1))

try:
    silence = 0
    while not rospy.is_shutdown():
        with condition:
            if not pending:
                condition.wait(1)
            batch = dict(pending)
            pending.clear()
        if not batch:
            silence += 1
            send(dict(kind='heartbeat'))
            if silence >= 15:
                raise RuntimeError('No sensor frames received from ROS 1')
        else:
            silence = 0
        for pid in os.environ['LIMO_ROS1_SENSOR_PIDS'].split():
            os.kill(int(pid), 0)
        if 'drive_status' in batch:
            send(dict(kind='drive_status', status=json.loads(batch['drive_status'].data)))
        if 'odom' in batch:
            odom_packet(batch['odom'])
        for kind, tf in batch.items():
            if kind.startswith('tf_'):
                tf_packet(tf, kind != 'tf_odom')
        if 'scan' in batch:
            scan_packet(batch['scan'])
        if 'rgbd' in batch:
            pair_packet(batch['rgbd'])
        if 'camera_info' in batch:
            info = batch['camera_info']
            send(dict(kind='camera_info', stamp=info.header.stamp.to_nsec(), frame=info.header.frame_id,
                      width=info.width, height=info.height, model=info.distortion_model,
                      d=info.D, k=info.K, r=info.R, p=info.P))
except IOError as error:
    if error.errno != errno.EPIPE:
        raise
finally:
    rospy.signal_shutdown('sensor stream ended')
PY
