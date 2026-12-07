#!/bin/bash
# Run the waypoint follower node — sends the robot on a maze tour
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
conda deactivate 2>/dev/null || true
source /opt/ros/jazzy/setup.bash
if [ -f "$SCRIPT_DIR/../../../install/setup.bash" ]; then
    source "$SCRIPT_DIR/../../../install/setup.bash"
fi
ros2 run umeonigiri_autonomy waypoint_follower
