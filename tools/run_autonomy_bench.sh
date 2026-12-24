#!/usr/bin/env bash
# Headless autonomy benchmark wrapper (S1-S4). See docs/superpowers/plans/2026-12-21-quality-100x/01-TRACK-AUTONOMY.md.
# Usage: tools/run_autonomy_bench.sh [--all] [--scenario S1_maze_precision] [--self-test]
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

# P13: software GL avoids frozen 0.092-0.130 m LiDAR on Panfrost (Mali-G610 only).
# On hosts with a working hardware GL context pass MEISTER_GL=hardware to use it.
export MEISTER_GL="${MEISTER_GL:-software}"
if [[ "$MEISTER_GL" == "software" ]]; then
  export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
  export GALLIUM_DRIVER="${GALLIUM_DRIVER:-llvmpipe}"
fi
export MEISTER_SIM_PROFILE="${MEISTER_SIM_PROFILE:-lite}"
export MEISTER_GUI="${MEISTER_GUI:-0}"
export MEISTER_RVIZ="${MEISTER_RVIZ:-0}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export GZ_IP=127.0.0.1
FASTDDS_PROFILE="$ROOT/ros/install/.meister_fastdds_profile.xml"
if [[ -s "$FASTDDS_PROFILE" && -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -z "${FASTDDS_DEFAULT_PROFILES_FILE:-}" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_PROFILE"
  export FASTDDS_DEFAULT_PROFILES_FILE="$FASTDDS_PROFILE"
fi

ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [[ -f "$ROS_SETUP" ]]; then
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
fi
if [[ -f "$ROOT/ros/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/ros/install/setup.bash"
fi

SCRIPT="$ROOT/ros/src/umeonigiri_autonomy/scripts/benchmark_autonomy.py"
if [[ "$#" -eq 0 ]]; then
  set -- --all
fi
python3 "$SCRIPT" "$@"
