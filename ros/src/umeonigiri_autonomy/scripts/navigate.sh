#!/bin/bash
# Send a navigation goal via the command line
# Usage: bash navigate.sh [x] [y] [yaw]
#   e.g. bash navigate.sh 3.5 3.5 1.57
set -eo pipefail
conda deactivate 2>/dev/null || true
source /opt/ros/jazzy/setup.bash
set -u

X="${1:-3.5}"
Y="${2:-3.5}"
YAW="${3:-0.0}"

# Validate finite numeric inputs and convert yaw to quaternion z,w safely via argv
read -r X Y QZ QW < <(python3 -c '
import math, sys
x, y, yaw = (float(a) for a in sys.argv[1:4])
if not all(math.isfinite(v) for v in (x, y, yaw)):
    raise ValueError("non-finite goal coordinate")
print(f"{x} {y} {math.sin(yaw / 2.0)} {math.cos(yaw / 2.0)}")
' "$X" "$Y" "$YAW")

echo "Sending navigation goal: x=$X, y=$Y, yaw=$YAW"
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {z: $QZ, w: $QW}}}}"
