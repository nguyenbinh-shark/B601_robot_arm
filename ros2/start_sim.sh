#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /opt/b601-ros/install/setup.bash
cd /work

args=(model:=rs use_rviz:="${1:-true}")
if [[ -n "${B601_SIM_SESSION:-}" && "${1:-true}" == true ]]; then
    source_config=/opt/b601-ros/install/share/rebotarm_moveit_config/launch/moveit.rviz
    desktop_config="${B601_SIM_SESSION}/b601-dong-bo.rviz"
    python3 /work/ros2/desktop_rviz.py "$source_config" "$desktop_config"
    args+=(rviz_config:="$desktop_config")
fi

MUJOCO_GL=egl LP_NUM_THREADS=2 /opt/b601-python/bin/python -m b601.ros_sim &
plant=$!
# This launch supplies the model, planner and RViz. The local MuJoCo node
# supplies the controller actions and measured state on /rebotarm.
ros2 launch rebotarm_moveit_config hardware.launch.py "${args[@]}" &
planning=$!
trap 'kill "$plant" "$planning" 2>/dev/null || true' EXIT
trap 'exit 0' INT TERM
wait -n "$plant" "$planning"
