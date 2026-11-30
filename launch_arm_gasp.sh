#!/usr/bin/env bash
# One-shot launcher for the virtual-arm grasp simulation with the Gazebo GUI.
# Usage: ./launch_arm_gasp.sh [--world maze|warehouse|empty] [--no-gz-gui] [--no-rviz] [-- <extra ros2 args>]
set -eo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
WORLD=maze
GZ_GUI=true
USE_RVIZ=true
EXTRA=()

usage() {
    echo "Usage: $0 [--world maze|warehouse|empty] [--no-gz-gui] [--no-rviz] [-- <extra ros2 args>]"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --world)
            WORLD="${2:?--world requires a value}"
            shift 2
            ;;
        --no-gz-gui)
            GZ_GUI=false
            shift
            ;;
        --no-rviz)
            USE_RVIZ=false
            shift
            ;;
        --)
            shift
            EXTRA=("$@")
            break
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 1
            ;;
    esac
done

case "$WORLD" in
    maze|warehouse|empty) ;;
    *) echo "Invalid world: $WORLD (expected maze, warehouse, or empty)" >&2; exit 1 ;;
esac

if [ ! -f "$SCRIPT_DIR/ros/install/setup.bash" ]; then
    echo "ERROR: ros/install/setup.bash not found. Run ./build.sh first." >&2
    exit 1
fi

ROS_SETUP=""
for _dir in /opt/ros/*/; do
    if [ -f "${_dir}setup.bash" ]; then
        ROS_SETUP="${_dir}setup.bash"
        break
    fi
done
if [ -z "$ROS_SETUP" ]; then
    echo "ERROR: ROS 2 setup.bash not found under /opt/ros/" >&2
    exit 1
fi

# shellcheck source=/dev/null
source "$ROS_SETUP"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/ros/install/setup.bash"

# Report missing prerequisites here instead of failing deep inside ros2 launch.
if ! ros2 pkg prefix umeonigiri_moveit_config >/dev/null 2>&1; then
    echo "ERROR: umeonigiri_moveit_config is not built. Run ./build.sh first." >&2
    exit 1
fi
if ! ros2 pkg prefix moveit_configs_utils >/dev/null 2>&1; then
    echo "ERROR: MoveIt 2 is missing. Run: sudo apt install -y ros-jazzy-moveit ros-jazzy-moveit-configs-utils" >&2
    exit 1
fi

# Keep this launcher independent of launch.sh: that script also starts rover SLAM/Nav2.
export GZ_IP=127.0.0.1
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"

# This machine exposes GL 4.6 via radeonsi; forcing llvmpipe makes gz rendering segfault
# (measured 2026-11-30). Keep software rendering opt-in for machines lacking a real GPU.
if [ "${MEISTER_GL:-hardware}" = "software" ]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    export GALLIUM_DRIVER=llvmpipe
fi

# simulation.launch.py rejects vision_target outside maze.
VISION_TARGET=false
if [ "$WORLD" = "maze" ]; then
    VISION_TARGET=true
fi

echo "=== Virtual arm grasp sim: world=$WORLD gz_gui=$GZ_GUI rviz=$USE_RVIZ ==="
exec ros2 launch umeonigiri_moveit_config auto_grasp.launch.py \
    mode:=sim \
    with_gazebo:=true \
    world:="$WORLD" \
    gz_gui:="$GZ_GUI" \
    use_rviz:="$USE_RVIZ" \
    vision_target:="$VISION_TARGET" \
    "${EXTRA[@]}"
