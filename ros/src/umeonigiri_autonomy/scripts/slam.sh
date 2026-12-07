#!/bin/bash
# Launch robot + Gazebo + SLAM (to generate a map before Nav2)
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
conda deactivate 2>/dev/null || true
source /opt/ros/jazzy/setup.bash
if [ -f "$SCRIPT_DIR/../../../install/setup.bash" ]; then
    source "$SCRIPT_DIR/../../../install/setup.bash"
fi

echo "============================================"
echo "  SLAM MODE — drive around to build a map"
echo "  Then run: bash scripts/save_map.sh nav_world"
if nvidia-smi &>/dev/null; then
    echo "  GPU DETECTED — running in GPU mode"
else
    echo "  NO GPU — running in CPU mode"
fi
echo "============================================"

ros2 launch "$(dirname "$0")/../launch/slam_map.launch.py"
