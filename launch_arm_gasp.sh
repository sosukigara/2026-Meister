#!/usr/bin/env bash
# One-shot launcher for the articulated eye-in-hand arm grasp simulation in Gazebo Harmonic.
# Usage: ./launch_arm_gasp.sh [--world grasp] [--detector auto|hybrid|color|yolo] [--no-gz-gui] [--no-rviz] [--no-bag] [--bag-dir <dir>] [-- <extra ros2 args>]
set -eo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
WORLD=grasp
DETECTOR=hybrid
GZ_GUI=true
USE_RVIZ=true
RECORD_BAG=true
BAG_DIR=""
EXTRA=()
ORIG_ARGS=("$@")

usage() {
    echo "Usage: $0 [--world grasp] [--detector auto|hybrid|color|yolo] [--no-gz-gui] [--no-rviz] [--no-bag] [--bag-dir <dir>] [-- <extra ros2 args>]"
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
        --no-bag)
            RECORD_BAG=false
            shift
            ;;
        --bag-dir)
            BAG_DIR="${2:?--bag-dir requires a value}"
            shift 2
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

START_ISO=$(date -Iseconds)
if [ "$RECORD_BAG" = "true" ]; then
    if [ -z "$BAG_DIR" ]; then
        BAG_DIR="$SCRIPT_DIR/rosbag/arm_gasp_bag_$(date +%Y%m%d_%H%M%S)"
    fi
    mkdir -p "$(dirname "$BAG_DIR")"
fi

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

write_run_meta() {
    [ -d "$BAG_DIR" ] || return 0
    local git_rev git_branch git_dirty
    git_rev=$(git -C "$SCRIPT_DIR" rev-parse HEAD 2>/dev/null || echo "unknown")
    git_branch=$(git -C "$SCRIPT_DIR" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "unknown")
    git_dirty=$(git -C "$SCRIPT_DIR" status --porcelain 2>/dev/null | wc -l | tr -d ' ')
    cat > "$BAG_DIR/run_meta.txt" <<EOF
started_at: $START_ISO
ended_at: $(date -Iseconds)
git_branch: $git_branch
git_commit: $git_rev
git_dirty_files: $git_dirty
world: $WORLD
detector: $DETECTOR
gz_gui: $GZ_GUI
use_rviz: $USE_RVIZ
ros_domain_id: $ROS_DOMAIN_ID
args: ${ORIG_ARGS[*]:-}
extra_launch_args: ${EXTRA[*]:-}
EOF
}

cleanup() {
    trap - INT TERM EXIT
    echo ""
    if [ "$RECORD_BAG" = "true" ]; then
        echo "=== 終了処理: rosbag を停止します ==="
    fi
    # Background jobs inherit SIGINT as ignored from the non-interactive shell; both
    # ros2 launch and rosbag2 handle SIGTERM and flush their state on shutdown.
    stop_pid "${LAUNCH_PID:-}"
    stop_pid "${BAG_PID:-}"
    kill_stale_nodes
    if [ "$RECORD_BAG" = "true" ] && [ -d "$BAG_DIR" ]; then
        write_run_meta
        local bag_size
        bag_size=$(du -sh "$BAG_DIR" 2>/dev/null | cut -f1 || echo "?")
        echo "=== rosbag 保存先: $BAG_DIR ($bag_size) ==="
        ros2 bag info "$BAG_DIR" 2>/dev/null || true
    fi
}
trap cleanup INT TERM EXIT
kill_stale_nodes

if [ "$RECORD_BAG" = "true" ]; then
    # Exclude high-bandwidth raw images (keep 2 Hz /detection_image/compressed),
    # 60 Hz RViz-only visualization streams (reconstructible from /joint_states),
    # 400+ Hz raw Gazebo joint states (/joint_states already mirrors them at 100 Hz),
    # redundant full-world Gazebo poses (per-model /gz/model/*/pose is authoritative),
    # unused MoveIt/RViz internals, and Fast DDS hidden _buf negotiation topics.
    BAG_EXCLUDE_REGEX='(^|/)(image_raw|detection_image)$|^/auto_grasp/(markers|tcp_path|planned_path)$|^/gz/arm/joint_states$|^/gz/world/poses$|^/(monitored_planning_scene|planning_scene|planning_scene_world|attached_collision_object|display_contacts|pipeline_state|trajectory_execution_event|display_planned_path)$|^/rviz_|^/events/|^/(move_action|execute_trajectory|pickup|place)/_action/|/_action/(send_goal|cancel_goal|get_result)/|/_buf(_cpu|/|$)|^/rosbag2_recorder/'

    echo "=== rosbag: 分析用トピック + アクション状態 + 圧縮HUD画像を保存 -> $BAG_DIR ==="
    # --include-hidden-topics captures arm/gripper action feedback & status while
    # --exclude-regex drops raw images and high-rate redundant streams (~95% smaller).
    ros2 bag record -a -s sqlite3 -o "$BAG_DIR" \
        --include-hidden-topics \
        --exclude-regex "$BAG_EXCLUDE_REGEX" &
    BAG_PID=$!
    # Subscriptions attach asynchronously; give the recorder time before nodes start publishing.
    sleep 2
    if ! kill -0 "$BAG_PID" 2>/dev/null; then
        echo "ERROR: ros2 bag record failed to start" >&2
        exit 1
    fi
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
