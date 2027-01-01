#!/usr/bin/env bash
# One-shot launcher for the articulated eye-in-hand arm grasp simulation in Gazebo Harmonic.
# Usage: ./scripts/launch_arm_gasp.sh [--world grasp] [--detector vision|yolo|yolo_strict|auto] [--no-gz-gui] [--no-rviz] [--bag|--no-bag] [--bag-dir <dir>] [-- <extra ros2 args>]
set -eo pipefail

_SELF="$(readlink -f "$0")"
SCRIPT_DIR="$(cd "${_SELF%/*}/.." && pwd)"
WORLD=grasp
DETECTOR=vision
GZ_GUI=true
USE_RVIZ=true
RECORD_BAG=false
BAG_DIR=""
EXTRA=()
ORIG_ARGS=("$@")

usage() {
    echo "Usage: $0 [--world grasp] [--detector vision|yolo|yolo_strict|auto] [--no-gz-gui] [--no-rviz] [--bag|--no-bag] [--bag-dir <dir>] [-- <extra ros2 args>]"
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
        --bag)
            RECORD_BAG=true
            shift
            ;;
        --no-bag)
            RECORD_BAG=false
            shift
            ;;
        --bag-dir)
            RECORD_BAG=true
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
    # Only the grasp world has the workbench targets; the other launch worlds
    # would silently run a mission with nothing to pick.
    grasp) ;;
    *) echo "Invalid world: $WORLD (expected grasp workbench world)" >&2; exit 1 ;;
esac

case "$DETECTOR" in
    yolo|yolo_strict|vision|auto) ;;
    *) echo "Invalid detector: $DETECTOR (expected yolo, yolo_strict, vision, or auto)" >&2; exit 1 ;;
esac

if [ ! -f "$SCRIPT_DIR/ros/install/setup.bash" ]; then
    echo "ERROR: ros/install/setup.bash not found. Run ./build first." >&2
    exit 1
fi

ROS_SETUP=""
if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
    ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
else
    for _dir in /opt/ros/*/; do
        if [ -f "${_dir}setup.bash" ]; then
            ROS_SETUP="${_dir}setup.bash"
            break
        fi
    done
fi
if [ -z "$ROS_SETUP" ]; then
    echo "ERROR: ROS 2 setup.bash not found under /opt/ros/" >&2
    exit 1
fi

# shellcheck source=/dev/null
source "$ROS_SETUP"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/ros/install/setup.bash"

if ! ros2 pkg prefix umeonigiri_moveit_config >/dev/null 2>&1; then
    echo "ERROR: umeonigiri_moveit_config is not built. Run ./build first." >&2
    exit 1
fi
if ! ros2 pkg prefix moveit_configs_utils >/dev/null 2>&1; then
    echo "ERROR: MoveIt 2 is missing. Run: sudo apt install -y ros-jazzy-moveit ros-jazzy-moveit-configs-utils" >&2
    exit 1
fi

export GZ_IP=127.0.0.1
export ROS_AUTOMATIC_DISCOVERY_RANGE="${MEISTER_DISCOVERY_RANGE:-SUBNET}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"

DEFAULT_GL="hardware"
case "$(uname -m)" in
    aarch64|arm64) DEFAULT_GL="software" ;;
esac
if [ "${MEISTER_GL:-$DEFAULT_GL}" = "software" ]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    export GALLIUM_DRIVER=llvmpipe
elif [ "$GZ_GUI" = "false" ] && [ -z "${__EGL_VENDOR_LIBRARY_FILENAMES:-}" ] && [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
    # Headless Gazebo OGRE2 camera sensors require NVIDIA EGL when both NVIDIA and Mesa ICDs exist.
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi

START_ISO=$(date -Iseconds)
if [ "$RECORD_BAG" = "true" ]; then
    if [ -z "$BAG_DIR" ]; then
        BAG_DIR="$SCRIPT_DIR/rosbag/arm_gasp_bag_$(date +%Y%m%d_%H%M%S)"
    fi
    mkdir -p "$(dirname "$BAG_DIR")"
fi

_pid_alive() {
    local pid="${1:-}" stat
    [ -n "$pid" ] || return 1
    stat=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ' || true)
    [ -n "$stat" ] && [[ "$stat" != Z* ]]
}

stop_pid() {
    local pid="${1:-}"
    if _pid_alive "$pid"; then
        kill -TERM "$pid" 2>/dev/null || true
        for _ in $(seq 1 50); do
            _pid_alive "$pid" || break
            sleep 0.1
        done
        if _pid_alive "$pid"; then
            kill -KILL "$pid" 2>/dev/null || true
        fi
    fi
    if [ -n "$pid" ]; then
        wait "$pid" 2>/dev/null || true
    fi
}

kill_stale_nodes() {
    # Prevent duplicate action servers (e.g. arm_gazebo_bridge) in this ROS_DOMAIN_ID from surviving Ctrl-C.
    local skip_pids=" $$ "
    local cur="$$"
    local ppid
    while [ "$cur" -gt 1 ] 2>/dev/null; do
        ppid=$(awk -F')' '{print $NF}' "/proc/$cur/stat" 2>/dev/null | awk '{print $2}' || true)
        if [ -z "${ppid:-}" ] || [ "$ppid" = "$cur" ]; then break; fi
        skip_pids="${skip_pids}${ppid} "
        cur="$ppid"
    done
    local pid
    local targets=()
    for pid in $(pgrep -f 'arm_gazebo_bridge|auto_grasp_node|sim_target_detector|arm_serial_bridge|move_group|rviz2|gz sim|ruby.*gz' 2>/dev/null || true); do
        case "$skip_pids" in
            *" $pid "*) continue ;;
        esac
        [ -r "/proc/$pid/environ" ] || continue
        if grep -qzxF "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" "/proc/$pid/environ" 2>/dev/null; then
            kill -TERM "$pid" 2>/dev/null || true
            targets+=("$pid")
        fi
    done
    if [ "${#targets[@]}" -gt 0 ]; then
        local i alive
        for i in 1 2 3 4 5 6 7 8 9 10; do
            alive=0
            for pid in "${targets[@]}"; do
                if kill -0 "$pid" 2>/dev/null; then
                    alive=1
                    break
                fi
            done
            [ "$alive" -eq 0 ] && break
            sleep 0.2
        done
        for pid in "${targets[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                kill -KILL "$pid" 2>/dev/null || true
            fi
        done
    fi
}

write_run_meta() {
    [ -d "$BAG_DIR" ] || return 0
    local git_rev git_branch git_dirty
    git_rev=$(git -C "$SCRIPT_DIR" rev-parse HEAD 2>/dev/null || echo "unknown")
    git_branch=$(git -C "$SCRIPT_DIR" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "unknown")
    git_dirty=$( (git -C "$SCRIPT_DIR" status --porcelain 2>/dev/null || true) | wc -l | tr -d ' ' )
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

_CLEANED=0
cleanup() {
    local rc=$?
    (( _CLEANED )) && exit "$rc"
    _CLEANED=1
    trap - INT TERM EXIT
    echo ""
    if [ "$RECORD_BAG" = "true" ]; then
        echo "[meister] Stopping rosbag..."
    fi
    stop_pid "${LAUNCH_PID:-}"
    stop_pid "${BAG_PID:-}"
    kill_stale_nodes
    "$SCRIPT_DIR/kill.sh" || true
    if [ "$RECORD_BAG" = "true" ] && [ -d "$BAG_DIR" ]; then
        write_run_meta
        local bag_size
        bag_size=$(du -sh "$BAG_DIR" 2>/dev/null | cut -f1 || echo "?")
        echo "[meister] Rosbag saved: $BAG_DIR ($bag_size)"
        ros2 bag info "$BAG_DIR" 2>/dev/null || true
    fi
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
kill_stale_nodes

if [ "$RECORD_BAG" = "true" ]; then
    BAG_EXCLUDE_REGEX='(^|/)(image_raw|image_rect|detection_image|grasp_image)$|/transition_event$|^/parameter_events$|^/bond$|^/model/[^/]+/joint_states$|^/map_metadata$|^/(local|global)_costmap/(costmap_raw|costmap_raw_updates|costmap_updates|published_footprint|.*_layer(_raw)?(_updates)?|voxel_grid|clearing_endpoints)$|^/auto_grasp/(markers|tcp_path|planned_path)$|^/gz/(chassis|arm)/|^/gz/world/poses$|^/(monitored_planning_scene|planning_scene|planning_scene_world|attached_collision_object|display_contacts|pipeline_state|trajectory_execution_event|display_planned_path)$|^/rviz_|^/events/|/_action/(feedback|send_goal|cancel_goal|get_result)|/_buf(_cpu|/|$)|^/rosbag2_recorder/'

    echo "[meister] Recording rosbag (MCAP zstd_fast: analysis topics + action state + compressed HUD) -> $BAG_DIR"
    ros2 bag record --all-topics -s mcap --storage-preset-profile zstd_fast \
        --max-cache-size 16777216 --disable-keyboard-controls \
        --custom-data mode=arm_grasp_sim -o "$BAG_DIR" \
        --exclude-regex "$BAG_EXCLUDE_REGEX" &
    BAG_PID=$!
    sleep 2
    if ! _pid_alive "$BAG_PID"; then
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
