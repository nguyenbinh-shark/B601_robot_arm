#!/usr/bin/env bash
# MoveIt 2 -> real B601-RS over SocketCAN. Requires B601_REAL_CONFIRM=1.
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /opt/b601-ros/install/setup.bash
cd /work

/opt/b601-python/bin/python -m b601.ros_real &
plant=$!
sleep 2
kill -0 "$plant"
ros2 launch rebotarm_moveit_config hardware.launch.py model:=rs use_rviz:="${1:-true}" &
planning=$!
trap 'kill -INT "$plant" 2>/dev/null; wait "$plant" 2>/dev/null; kill "$planning" 2>/dev/null || true' EXIT
trap 'exit 0' INT TERM
wait -n "$plant" "$planning"
