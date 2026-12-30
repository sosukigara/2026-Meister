#!/usr/bin/env bash
# Launch RViz2 on a remote PC to view topics from Meister on the same ROS_DOMAIN_ID.
# Usage: ./rviz_remote.sh [--domain N] [--config path.rviz] [--sim]
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
DOMAIN="${ROS_DOMAIN_ID:-5}"
CONFIG="${RVIZ_CONFIG:-$SCRIPT_DIR/ros/src/umeonigiri_autonomy/config/rviz_remote.rviz}"
USE_SIM_TIME="${USE_SIM_TIME:-false}"
DISCOVERY_RANGE="${MEISTER_DISCOVERY_RANGE:-SUBNET}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --domain|-d)
            DOMAIN="$2"
            shift 2
            ;;
        --config|-c)
            CONFIG="$2"
            shift 2
            ;;
        --sim)
            USE_SIM_TIME="true"
            shift
            ;;
        --help|-h)
            echo "Usage: $0 [--domain N] [--config path.rviz] [--sim]"
            echo "Env: ROS_DOMAIN_ID (default 5), MEISTER_DISCOVERY_RANGE (default SUBNET), RVIZ_CONFIG"
            exit 0
            ;;
        *)
            echo "Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
    for _dir in /opt/ros/*/; do
        if [[ -f "${_dir}setup.bash" ]]; then
            ROS_SETUP="${_dir}setup.bash"
            break
        fi
    done
fi
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "ERROR: ROS setup.bash not found under /opt/ros" >&2
    exit 1
fi
source "$ROS_SETUP"

if [[ -f "$SCRIPT_DIR/ros/install/setup.bash" ]]; then
    source "$SCRIPT_DIR/ros/install/setup.bash"
fi

export ROS_DOMAIN_ID="$DOMAIN"
export ROS_AUTOMATIC_DISCOVERY_RANGE="$DISCOVERY_RANGE"

echo "=== RViz Remote: domain=$ROS_DOMAIN_ID / range=$ROS_AUTOMATIC_DISCOVERY_RANGE / sim_time=$USE_SIM_TIME ==="
RVIZ_ARGS=()
if [[ -f "$CONFIG" ]]; then
    echo "=== Config: $CONFIG ==="
    RVIZ_ARGS+=(-d "$CONFIG")
fi

exec ros2 run rviz2 rviz2 "${RVIZ_ARGS[@]}" --ros-args -p "use_sim_time:=$USE_SIM_TIME"
