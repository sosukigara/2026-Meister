#!/bin/bash
set -eo pipefail

WORKSPACE_ROOT=$(cd "$(dirname "$0")" && pwd)
cd "$WORKSPACE_ROOT"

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
source "$ROS_SETUP"

WORKERS=$(nproc)
[ "$WORKERS" -gt 8 ] && WORKERS=8

# Default to Release: -O0 slows image pre/post-processing several-fold on RK3588. Override with BUILD_TYPE=Debug.
BUILD_TYPE="${BUILD_TYPE:-Release}"

echo "=== ビルド開始 (workers=$WORKERS, type=$BUILD_TYPE) ==="
cd "$WORKSPACE_ROOT/ros"
# CMake can pick a local Python without catkin_pkg, which breaks ament packages.
colcon build --symlink-install --parallel-workers "$WORKERS" \
    --cmake-args -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DPython3_EXECUTABLE=/usr/bin/python3 \
    --packages-select umeonigiri_description umeonigiri_vision umeonigiri_webnav umeonigiri_serial_bridge umeonigiri_autonomy umeonigiri_lidar umeonigiri_moveit_config
echo "=== ビルド完了 ==="
