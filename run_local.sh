#!/usr/bin/env bash
set -eo pipefail

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
distro=${ROS_DISTRO:-jazzy}
source "/opt/ros/$distro/setup.bash"
if [[ -f "$workspace/.venv/bin/activate" ]]; then
    source "$workspace/.venv/bin/activate"
fi
source "$workspace/install/local_setup.bash"

# The optional, unpacked Jazzy dependencies live entirely inside this checkout.
runtime="$workspace/.runtime"
jazzy="$runtime/opt/ros/jazzy"
if [[ "$distro" == jazzy && -d "$jazzy" ]]; then
    export AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH:+$AMENT_PREFIX_PATH:}$jazzy"
    export LD_LIBRARY_PATH="$jazzy/lib:$runtime/usr/lib/x86_64-linux-gnu:$runtime/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export PYTHONPATH="$jazzy/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
fi
export ROS_LOG_DIR="${ROS_LOG_DIR:-$workspace/log/ros}"
export MPLCONFIGDIR="${MPLCONFIGDIR:-$workspace/log/matplotlib}"
mkdir -p -- "$ROS_LOG_DIR" "$MPLCONFIGDIR"
if [[ "${1:-}" == --ros2 ]]; then
    shift
    exec ros2 "$@"
fi
if [[ "${1:-}" == --start-exploration ]]; then
    timeout 20s ros2 service call /limo/exploration/start std_srvs/srv/Trigger '{}'
    exec ros2 topic echo /limo/mapping/state std_msgs/msg/String \
        --qos-durability transient_local --qos-reliability reliable --qos-depth 1 --field data
fi
exec ros2 launch limo_gesture_nav gesture_nav_bringup.launch.py "$@"
