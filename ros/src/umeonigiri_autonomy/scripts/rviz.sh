#!/bin/bash
# Open RViz with the Nav2 config (map + costmaps + paths + AMCL particles)
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
if [ -z "${ROS_DISTRO:-}" ] || [[ ":${AMENT_PREFIX_PATH:-}:" != *":umeonigiri_autonomy:"* && "${AMENT_PREFIX_PATH:-}" != *"umeonigiri_autonomy"* ]]; then
  conda deactivate 2>/dev/null || true
  source /opt/ros/jazzy/setup.bash
  source "$SCRIPT_DIR/../../../install/setup.bash"
fi
exec rviz2 -d "$SCRIPT_DIR/../config/nav2_rviz.rviz" --ros-args -p use_sim_time:=${MEISTAR_USE_SIM_TIME:-true}
