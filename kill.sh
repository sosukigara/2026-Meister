#!/usr/bin/env bash
# Only touch processes in TARGET_DOMAIN so other ROS stacks (e.g. robocon) are unaffected.
# Usage: ./kill.sh [custom_pattern]
set -euo pipefail

TARGET_DOMAIN="${ROS_DOMAIN_ID:-5}"
export ROS_DOMAIN_ID="$TARGET_DOMAIN"
CUSTOM_PAT=""
if [[ $# -gt 0 ]]; then
  if [[ "$1" == "--" ]]; then
    if [[ $# -lt 2 || -z "${2:-}" ]]; then
      echo "ERROR: custom_pattern cannot be empty" >&2
      exit 2
    fi
    CUSTOM_PAT="$2"
  elif [[ "$1" == -* ]]; then
    echo "Usage: ./kill.sh [--] [custom_pattern]" >&2
    exit 2
  elif [[ -z "$1" ]]; then
    echo "ERROR: custom_pattern cannot be empty" >&2
    exit 2
  else
    CUSTOM_PAT="$1"
  fi
fi

# Fast native single-pass /proc cleaner (~1-2 ms vs ~50-200 ms bash+pgrep+grep) when available.
if [[ "$0" == /* && ! -L "$0" ]]; then
  _SELF="$0"
else
  _SELF="$(readlink -f "$0")"
fi
_ROOT="${_SELF%/*}"
_FAST_CLEANER="$_ROOT/ros/install/.meister_fast_build"
if [[ -x "$_FAST_CLEANER" ]]; then
  if [[ -n "$CUSTOM_PAT" ]]; then
    exec "$_FAST_CLEANER" --clean-stale "$TARGET_DOMAIN" "$CUSTOM_PAT"
  else
    exec "$_FAST_CLEANER" --clean-stale "$TARGET_DOMAIN"
  fi
fi

# Collect self + ancestor PIDs so kill.sh never targets its own caller shell (e.g. launch).
SKIP_PIDS=" $$ "
_cur="$$"
while [ "$_cur" -gt 1 ] 2>/dev/null; do
  _ppid=$(awk -F')' '{print $NF}' "/proc/$_cur/stat" 2>/dev/null | awk '{print $2}' || true)
  if [ -z "${_ppid:-}" ] || [ "$_ppid" = "$_cur" ]; then break; fi
  SKIP_PIDS="${SKIP_PIDS}${_ppid} "
  _cur="$_ppid"
done

# Combined regex avoids 70+ sequential pgrep forks per invocation.
PATTERN='ros-args|ros2 launch|ros2 run|ros2 bag record|ros2 daemon|ros2-daemon|gz sim|gz launch|slam_toolbox|umeonigiri_webnav_server|robot_state_publisher|ros_gz_bridge|parameter_bridge|rviz2|component_container|meister_component_container|lifecycle_manager|bt_navigator|controller_server|planner_server|smoother_server|behavior_server|waypoint_follower|velocity_smoother|map_server|amcl|param_dashboard|smartphone_receiver|unified_udp_bridge|gamepad_command_to_joy|mode_and_goal_manager|monitor_node|detection_node|pc_camera|d500_node|arm_gazebo_bridge|auto_grasp_node|sim_target_detector|nav_mode_manager|chassis_4ws_gazebo_bridge|active_suspension_controller|umeonigiri_foc_bridge|umeonigiri_imu_bridge|umeonigiri_serial_bridge|yolo_grasp_node'
if [ -n "$CUSTOM_PAT" ]; then
  PATTERN="$CUSTOM_PAT"
fi

list_target_pids() {
  local pid
  local -a matched=()
  mapfile -t matched < <(pgrep -f -- "$PATTERN" 2>/dev/null || true)
  for pid in "${matched[@]}"; do
    [[ -n "$pid" ]] || continue
    case "$SKIP_PIDS" in
      *" $pid "*) continue ;;
    esac
    [ -r "/proc/$pid/environ" ] || continue
    if grep -qzxF "ROS_DOMAIN_ID=${TARGET_DOMAIN}" "/proc/$pid/environ" 2>/dev/null; then
      echo "$pid"
    elif [[ "$TARGET_DOMAIN" == "0" ]] && ! grep -qz '^ROS_DOMAIN_ID=' "/proc/$pid/environ" 2>/dev/null; then
      echo "$pid"
    fi
  done
}

mapfile -t PIDS < <(list_target_pids)
if [ "${#PIDS[@]}" -eq 0 ]; then
  echo "[meister] No stale ROS processes on domain $TARGET_DOMAIN."
  exit 0
fi

echo "[meister] Stopping ROS processes on domain $TARGET_DOMAIN (SIGINT)..."
kill -INT "${PIDS[@]}" 2>/dev/null || true

# Poll every 50ms up to 1.5s instead of unconditional sleep 3.
for _ in $(seq 1 30); do
  mapfile -t PIDS < <(list_target_pids)
  [ "${#PIDS[@]}" -eq 0 ] && break
  sleep 0.05
done

if [ "${#PIDS[@]}" -gt 0 ]; then
  echo "[meister] Force-stopping remaining processes (SIGKILL)..."
  kill -KILL "${PIDS[@]}" 2>/dev/null || true
  for _ in $(seq 1 10); do
    mapfile -t PIDS < <(list_target_pids)
    [ "${#PIDS[@]}" -eq 0 ] && break
    sleep 0.05
  done
fi

if [ "${#PIDS[@]}" -eq 0 ]; then
  echo "[meister] All ROS processes on domain $TARGET_DOMAIN stopped."
else
  left="${#PIDS[@]}"
  echo "[meister] WARN: $left process(es) still running on domain $TARGET_DOMAIN:"
  (IFS=,; ps -o pid=,args= -p "${PIDS[*]}" 2>/dev/null) || true
fi
