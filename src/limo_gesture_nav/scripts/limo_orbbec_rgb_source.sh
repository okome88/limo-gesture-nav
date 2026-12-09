#!/usr/bin/env bash
set -e
exec 3>&1
exec 1>&2
source /opt/ros/melodic/setup.bash
source "$HOME/agilex_ws/devel/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11471 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
if ss -ltn | awk '$4 ~ /:11471$/ {found=1} END {exit !found}'; then
    echo 'The separate Orbbec ROS master port is already in use'
    exit 1
fi
work=$(mktemp -d /tmp/limo-orbbec-rgb.XXXXXXXX)
export ROS_LOG_DIR="$work"
roslaunch astra_camera dabai_u3.launch camera:=limo_orbbec load_driver:=false publish_tf:=false \
    rgb_processing:=false depth_processing:=false depth_registered_processing:=false \
    hw_registered_processing:=false >"$work/launch.log" 2>&1 &
camera_pid=$!
cleanup() {
    kill -INT "$camera_pid" 2>/dev/null || true
    wait "$camera_pid" 2>/dev/null || true
    rm -rf -- "$work"
}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM
export LIMO_ORBBEC_PID="$camera_pid"
python - <<'PY'
from __future__ import print_function

import errno
import os
import struct
import threading
import time

import rospy
from sensor_msgs.msg import CompressedImage

wire = os.fdopen(3, 'wb', 0)
condition = threading.Condition()
pending = [None]

def capture(msg):
    with condition:
        pending[0] = msg
        condition.notify()

rospy.init_node('limo_orbbec_rgb_stream')
sub = rospy.Subscriber('/limo_orbbec/rgb/image_raw/compressed', CompressedImage,
                       capture, queue_size=1, buff_size=2**20)
last = time.time()
next_frame = 0.
try:
    while not rospy.is_shutdown():
        with condition:
            if pending[0] is None:
                condition.wait(.2)
            msg, pending[0] = pending[0], None
        os.kill(int(os.environ['LIMO_ORBBEC_PID']), 0)
        now = time.time()
        if msg is not None and now >= next_frame and 0 < len(msg.data) <= 1000000:
            stamp = msg.header.stamp.to_nsec() or rospy.Time.now().to_nsec()
            wire.write(struct.pack('!QI', stamp, len(msg.data)) + msg.data)
            last, next_frame = now, now + .20
        if now - last > 10:
            raise RuntimeError('Orbbec RGB frames stopped arriving')
except IOError as error:
    if error.errno != errno.EPIPE:
        raise
finally:
    rospy.signal_shutdown('RGB stream ended')
PY
