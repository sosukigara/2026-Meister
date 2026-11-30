#!/usr/bin/env bash
# One-shot launcher for the articulated eye-in-hand arm grasp simulation in Gazebo Harmonic.
# Usage: ./launch_arm_gasp.sh [--world grasp] [--detector auto|hybrid|color|yolo] [--no-gz-gui] [--no-rviz] [-- <extra ros2 args>]
set -eo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
WORLD=grasp
DETECTOR=hybrid
GZ_GUI=true
USE_RVIZ=true
EXTRA=()

usage() {
    echo "Usage: $0 [--world grasp|empty|maze|warehouse] [--detector hybrid|color|yolo] [--no-gz-gui] [--no-rviz] [-- <extra ros2 args>]"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --world)
            WORLD="${2:?--world requires a value}"
            shift 2
            ;;
        --detector)
            DETECTOR="${2:?--detector requires a value}"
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
    # Only the grasp world has the colour-coded workbench targets; the other
    # launch worlds would silently run a mission with nothing to pick.
    grasp) ;;
    *) echo "Invalid world: $WORLD (expected grasp workbench world)" >&2; exit 1 ;;
esac

case "$DETECTOR" in
    hybrid|color|yolo|auto) ;;
    *) echo "Invalid detector: $DETECTOR (expected hybrid, color, yolo, or auto)" >&2; exit 1 ;;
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

if ! ros2 pkg prefix umeonigiri_moveit_config >/dev/null 2>&1; then
    echo "ERROR: umeonigiri_moveit_config is not built. Run ./build.sh first." >&2
    exit 1
fi
if ! ros2 pkg prefix moveit_configs_utils >/dev/null 2>&1; then
    echo "ERROR: MoveIt 2 is missing. Run: sudo apt install -y ros-jazzy-moveit ros-jazzy-moveit-configs-utils" >&2
    exit 1
fi

export GZ_IP=127.0.0.1
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"

if [ "${MEISTER_GL:-hardware}" = "software" ]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    export GALLIUM_DRIVER=llvmpipe
fi

BAG_DIR="$SCRIPT_DIR/rosbag/arm_gasp_bag_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SCRIPT_DIR/rosbag"

stop_pid() {
    local pid="${1:-}"
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    fi
}

kill_stale_nodes() {
    # Prevent duplicate action servers (e.g. arm_gazebo_bridge) from surviving Ctrl-C.
    pkill -TERM -f 'arm_gazebo_bridge|auto_grasp_node|sim_target_detector|arm_serial_bridge' 2>/dev/null || true
}

cleanup() {
    trap - INT TERM EXIT
    echo ""
    echo "=== 終了処理: rosbag を停止します ==="
    # Background jobs inherit SIGINT as ignored from the non-interactive shell; both
    # ros2 launch and rosbag2 handle SIGTERM and flush their state on shutdown.
    stop_pid "${LAUNCH_PID:-}"
    stop_pid "${BAG_PID:-}"
    kill_stale_nodes
    echo "=== rosbag 保存先: $BAG_DIR ==="
}
trap cleanup INT TERM EXIT
kill_stale_nodes

echo "=== rosbag: 画像以外のトピック/サービスを保存 -> $BAG_DIR ==="
# 画像は1フレーム約0.9MBでbagの大半を占め、アーム動作解析には不要なため記録しない。
ros2 bag record -a -s sqlite3 -o "$BAG_DIR" \
    --exclude-topics /arm_camera/image_raw /detection_image &
BAG_PID=$!
# Subscriptions attach asynchronously; give the recorder time before nodes start publishing.
sleep 2
if ! kill -0 "$BAG_PID" 2>/dev/null; then
    echo "ERROR: ros2 bag record failed to start" >&2
    exit 1
fi

echo "=== Eye-in-hand arm grasp sim: world=$WORLD detector=$DETECTOR gz_gui=$GZ_GUI rviz=$USE_RVIZ ==="
ros2 launch umeonigiri_moveit_config auto_grasp.launch.py \
    mode:=sim \
    with_gazebo:=true \
    world:="$WORLD" \
    detector:="$DETECTOR" \
    gz_gui:="$GZ_GUI" \
    use_rviz:="$USE_RVIZ" \
    "${EXTRA[@]}" &
LAUNCH_PID=$!

wait "$LAUNCH_PID"
