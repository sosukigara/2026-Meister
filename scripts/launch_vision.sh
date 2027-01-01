#!/usr/bin/env bash
# Standalone vision launcher (shares pc_vision.launch.py with launch, no Nav2/Gazebo).
# Env overrides: DEVICE, RATE, CAM_FPS, CAM_WIDTH, CAM_HEIGHT, THREADS, CONF, RVIZ=1, AFFINITY, MODEL.
set -eo pipefail
ulimit -n 65536 2>/dev/null || true

DEVICE="${DEVICE:-/dev/video0}"
RATE="${RATE:-30.0}"
# Keep camera FPS >= processing rate to avoid phase-drift frame drops.
CAM_FPS="${CAM_FPS:-30.0}"
CAM_WIDTH="${CAM_WIDTH:-1280}"
CAM_HEIGHT="${CAM_HEIGHT:-720}"
THREADS="${THREADS:-4}"
CONF="${CONF:-0.25}"
RVIZ="${RVIZ:-0}"
BACKEND="${BACKEND:-}"
# Pin inference to RK3588 big cores (4-7 A76; 0-3 A55 is ~4x slower) on aarch64 with >= 8 cores. Empty disables taskset.
if [ -z "${AFFINITY+x}" ]; then
    if [ "$(uname -m 2>/dev/null || true)" = "aarch64" ] && [ "$(nproc 2>/dev/null || echo 1)" -ge 8 ]; then
        AFFINITY="4-7"
    else
        AFFINITY=""
    fi
fi
MODEL="${MODEL:-}"

_SELF="$(readlink -f "$0")"
SCRIPT_DIR="$(cd "${_SELF%/*}/.." && pwd)"
cd "$SCRIPT_DIR"

if [ ! -f "ros/install/setup.bash" ]; then
    echo "[meister] ERROR: ros/install/setup.bash not found. Run ./build first." >&2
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
source "$ROS_SETUP"
source ros/install/setup.bash

# Scope process cleanup to ROS_DOMAIN_ID to avoid touching other ROS stacks.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${MEISTER_DISCOVERY_RANGE:-SUBNET}"

VISION_PROCS=(detection_node yolo_grasp_node pc_camera rqt_image_view rviz2)

kill_vision() {
  local skip_pids=" $$ "
  local cur="$$"
  local ppid
  while [ "$cur" -gt 1 ] 2>/dev/null; do
    ppid=$(awk -F')' '{print $NF}' "/proc/$cur/stat" 2>/dev/null | awk '{print $2}' || true)
    if [ -z "${ppid:-}" ] || [ "$ppid" = "$cur" ]; then break; fi
    skip_pids="${skip_pids}${ppid} "
    cur="$ppid"
  done
  local name pid matched=()
  for name in "${VISION_PROCS[@]}"; do
    for pid in $(pgrep -f "$name" 2>/dev/null || true); do
      case "$skip_pids" in
        *" $pid "*) continue ;;
      esac
      [ -r "/proc/$pid/environ" ] || continue
      if grep -qzxF "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" "/proc/$pid/environ" 2>/dev/null; then
        kill "$pid" 2>/dev/null || true
        matched+=("$pid")
      fi
    done
  done
  if [ "${#matched[@]}" -gt 0 ]; then
    local i still_alive
    for i in $(seq 1 20); do
      still_alive=0
      for pid in "${matched[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
          still_alive=1
          break
        fi
      done
      [ "$still_alive" -eq 0 ] && break
      sleep 0.1
    done
    for pid in "${matched[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then
        kill -9 "$pid" 2>/dev/null || true
      fi
    done
  fi
}

echo "[meister] Stopping existing vision processes..."
kill_vision
sleep 1

_pid_alive() {
    local pid="${1:-}" stat
    [ -n "$pid" ] || return 1
    stat=$(ps -o stat= -p "$pid" 2>/dev/null | tr -d ' ' || true)
    [ -n "$stat" ] && [[ "$stat" != Z* ]]
}

_CLEANED=0
cleanup() {
    local rc=$?
    (( _CLEANED )) && exit "$rc"
    _CLEANED=1
    trap - SIGINT SIGTERM EXIT
    echo ""
    echo "[meister] Shutting down vision..."
    for _pid in "${LAUNCH_PID:-}" "${VIEWER_PID:-}" "${RVIZ_PID:-}"; do
        if [ -n "$_pid" ] && kill -0 "$_pid" 2>/dev/null; then
            kill "$_pid" 2>/dev/null || true
        fi
    done
    kill_vision
    for _pid in "${LAUNCH_PID:-}" "${VIEWER_PID:-}" "${RVIZ_PID:-}"; do
        if [ -n "$_pid" ]; then
            wait "$_pid" 2>/dev/null || true
        fi
    done
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' SIGINT
trap 'exit 143' SIGTERM

echo "[meister] Starting vision pipeline..."
if [ -z "$BACKEND" ]; then
    if [ "$(uname -m)" = "aarch64" ] && { [ -f /usr/lib/librknnrt.so ] || [ -f /usr/local/lib/librknnrt.so ]; }; then
        BACKEND="npu"
    else
        BACKEND="onnx"
    fi
fi
_MODELS_ROOT="$SCRIPT_DIR/ros/src/umeonigiri_vision/models"
if [ ! -d "$_MODELS_ROOT" ]; then
    _git_common="$(git -C "$SCRIPT_DIR" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || true)"
    if [ -n "$_git_common" ] && [ -d "${_git_common%/.git}/ros/src/umeonigiri_vision/models" ]; then
        _MODELS_ROOT="${_git_common%/.git}/ros/src/umeonigiri_vision/models"
    fi
fi
if [ -z "$MODEL" ] && [ "$BACKEND" = "npu" ]; then
    for _cand in \
        "$_MODELS_ROOT/yolo11m-hybrid-zoo.rknn" \
        "$_MODELS_ROOT/yolo11m-zoo.rknn" \
        "$_MODELS_ROOT/yolo11l-832x480-hybrid-zoo.rknn" \
        "$_MODELS_ROOT/yolo11l-832x480-zoo.rknn" \
        "$_MODELS_ROOT/yolo11l-zoo.rknn" \
        "$_MODELS_ROOT/yolo11s-640x384-zoo.rknn" \
        "$_MODELS_ROOT/yolo11s-zoo.rknn" \
        "$_MODELS_ROOT/yolov8m-zoo.rknn" \
        "$_MODELS_ROOT/yolov8s-zoo.rknn" \
        "$_MODELS_ROOT/yolov8n-640x384-zoo.rknn" \
        "$_MODELS_ROOT/yolov8n.rknn" \
        "$_MODELS_ROOT/yolov8n-zoo.rknn"; do
        if [ -f "$_cand" ]; then
            MODEL="$_cand"
            break
        fi
    done
fi
echo "[meister] Vision     backend=$BACKEND  cam=$DEVICE (${CAM_WIDTH}x${CAM_HEIGHT} @ ${CAM_FPS}Hz)  rate=${RATE}Hz  threads=$THREADS"
TASKSET_CMD=()
if [ -n "$AFFINITY" ]; then
    if command -v taskset >/dev/null 2>&1; then
        echo "[meister] Affinity   cores=$AFFINITY (big-core pinned)"
        TASKSET_CMD=(taskset -c "$AFFINITY")
    else
        echo "[meister] WARN: taskset not found; skipping CPU affinity ($AFFINITY)." >&2
    fi
fi
LAUNCH_ARGS=(
    backend:="$BACKEND"
    use_pc_camera:=true
    device:="$DEVICE"
    camera_width:="$CAM_WIDTH"
    camera_height:="$CAM_HEIGHT"
    camera_fps:="$CAM_FPS"
    image_topic:=/camera/image_raw
    rate:="$RATE"
    inference_threads:="$THREADS"
    conf_threshold:="$CONF"
)
if [ -n "$MODEL" ]; then
    echo "[meister] Model      $MODEL"
    export MEISTER_VISION_MODEL="$MODEL"
    if [ "$BACKEND" = "npu" ]; then
        LAUNCH_ARGS+=(rknn_model:="$MODEL")
    else
        LAUNCH_ARGS+=(model_path:="$MODEL")
    fi
fi
"${TASKSET_CMD[@]}" ros2 launch umeonigiri_vision pc_vision.launch.py "${LAUNCH_ARGS[@]}" &
LAUNCH_PID=$!

HAS_DISPLAY=0
if [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
    HAS_DISPLAY=1
    ros2 run rqt_image_view rqt_image_view /detection_image &
    VIEWER_PID=$!

    if [ "$RVIZ" = "1" ]; then
        RVIZ_CFG="$(ros2 pkg prefix umeonigiri_vision)/share/umeonigiri_vision/rviz/detection.rviz"
        rviz2 -d "$RVIZ_CFG" &
        RVIZ_PID=$!
    fi
else
    echo "[meister] Display    headless; skipping rqt_image_view / RViz"
fi

if [ "$HAS_DISPLAY" = "1" ]; then
    # detection_node pauses inference when /detection_image has 0 subscribers; verify viewer attached.
    for _ in $(seq 1 15); do
      if ! _pid_alive "$LAUNCH_PID"; then
        echo "[meister] ERROR: ros2 launch exited unexpectedly" >&2
        wait "$LAUNCH_PID" || exit $?
        exit 1
      fi
      _topic_info="$(timeout 3 ros2 topic info --no-daemon /detection_image 2>/dev/null || true)"
      if [[ "$_topic_info" =~ Subscription\ count:\ [1-9] ]]; then
        break
      fi
      sleep 1
    done
    _topic_info="$(timeout 3 ros2 topic info --no-daemon /detection_image 2>/dev/null || true)"
    if [[ ! "$_topic_info" =~ Subscription\ count:\ [1-9] ]]; then
      echo "[meister] ERROR: rqt_image_view is not subscribed to /detection_image." >&2
      echo "          Check whether the viewer window opened or rqt_image_view is installed." >&2
    fi
fi

echo ""
echo "────────────────────────────────────────────────────────────"
echo "  VISION READY"
echo "────────────────────────────────────────────────────────────"
echo "  Viewer      rqt_image_view (/detection_image)"
echo "  Detections  ros2 topic echo /detections --once"
echo "  Rate        ros2 topic hz /detection_image"
echo "  Raw feed    ros2 run rqt_image_view rqt_image_view /camera/image_raw"
if [ "$RVIZ" = "1" ]; then
  echo "  RViz        showing /detection_image in Detection Image"
fi
echo "────────────────────────────────────────────────────────────"
echo "  Press Ctrl+C to stop."
echo ""

wait "$LAUNCH_PID"
