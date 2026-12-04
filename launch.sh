#!/bin/bash
# Usage: ./launch.sh [--gazebo|--sim [grasp_arena|warehouse|maze|empty|stairs]]
# Real mode (default) requires LD-D500 + ESP32. Run ./build.sh first.
set -eo pipefail

SIM=0
if [ "${1:-}" = "--gazebo" ] || [ "${1:-}" = "--sim" ]; then
    SIM=1
    shift
fi

if [ "$SIM" -eq 1 ]; then
    WORLD="${1:-grasp_arena}"
    case "$WORLD" in
        grasp_arena|warehouse|maze|empty|stairs) ;;
        *)
            echo "Usage: $0 --gazebo [grasp_arena|warehouse|maze|empty|stairs]"
            exit 1
            ;;
    esac
fi

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
WORKSPACE_ROOT=$(cd "$SCRIPT_DIR" && pwd)

cd "$WORKSPACE_ROOT"

if [ ! -f "ros/install/setup.bash" ]; then
    echo "ERROR: ros/install/setup.bash が見つかりません。先に ./build.sh を実行してください。" >&2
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
source "$ROS_SETUP"
source ros/install/setup.bash

# Force TCP localhost; UDP multicast discovery fails when VPN (tun0) is active.
export GZ_IP=127.0.0.1

# Restrict DDS to localhost (replaces deprecated ROS_LOCALHOST_ONLY=1).
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Fixed default domain to isolate from other ROS stacks; override via ROS_DOMAIN_ID.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"

# Clear leftover ROS/gz/Web UI processes before launching to avoid port/topic conflicts.
echo "=== 既存の ROS プロセスを終了します ==="
"$WORKSPACE_ROOT/kill.sh" || true

cleanup() {
    echo ""
    echo "システムを終了しています..."
    # ここは set -e の下で走る。何も見つからない pkill が 1 を返した時点で trap ごと
    # 打ち切られ、Gazebo/Nav2/Web UI が孤児として残って次の起動とポートを奪い合う。
    # 個別の pkill を並べず、ドメイン単位で掃除する kill.sh に一本化する。
    pkill -P $$ || true
    "$WORKSPACE_ROOT/kill.sh" || true
    echo "完了。"
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

# Web UI が上がらなかった時の案内。シミュレーション/実機の両方から呼ぶ。
warn_webui_missing() {
    echo "   警告: Web UI (http://localhost:8088) が応答しません。"
    echo "         占有元の確認: ss -ltnp 'sport = :8088'"
    echo "         残存サーバの停止: pkill -f umeonigiri_webnav_server"
}

# Real-mode serial ports (prefer /dev/serial/by-id or by-path; must not collide).
export MEISTAR_SERIAL_PORT="${MEISTAR_SERIAL_PORT:-/dev/ttyUSB0}"
export MEISTAR_LIDAR_PORT="${MEISTAR_LIDAR_PORT:-/dev/ttyUSB1}"

echo "=== Gazebo + SLAM + Nav2 + アーム自動把持 + Web UI を起動します ==="
if [ "$SIM" -eq 1 ]; then
    echo "=== Mode: simulation (Gazebo full stack) / World: $WORLD ==="
    export MEISTAR_USE_SIM_TIME=true
    # Use hardware GL on x86_64 (NVIDIA/AMD/Intel); forcing llvmpipe on Mesa 25.2+ segfaults
    # libEGL_mesa inside Ogre2 GL3PlusRenderSystem. Keep llvmpipe default only on ARM64 (Panfrost).
    ARCH=$(uname -m)
    case "$ARCH" in
        aarch64|arm64) DEFAULT_GL="software" ;;
        *) DEFAULT_GL="hardware" ;;
    esac
    GL_MODE="${MEISTER_GL:-$DEFAULT_GL}"
    if [ "$GL_MODE" = "software" ]; then
        unset __EGL_VENDOR_LIBRARY_FILENAMES
        export LIBGL_ALWAYS_SOFTWARE=1
        export GALLIUM_DRIVER=llvmpipe
        echo "=== GL: software (llvmpipe)。実 GPU があるなら MEISTER_GL=hardware ==="
    else
        unset LIBGL_ALWAYS_SOFTWARE
        unset GALLIUM_DRIVER
        if [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
            export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
        fi
        echo "=== GL: hardware ($ARCH ネイティブGPU。ソフトウェア描画は MEISTER_GL=software) ==="
    fi
    SIM_PROFILE="${MEISTER_SIM_PROFILE:-lite}"
    WITH_ARM="${MEISTER_WITH_ARM:-true}"
    echo "=== センサ: $SIM_PROFILE / アーム統合: $WITH_ARM ==="
    ros2 launch umeonigiri_autonomy mapping_nav.launch.py "world:=$WORLD" \
        "gui:=$([ "${MEISTER_GUI:-1}" = "0" ] && echo false || echo true)" \
        "sensor_profile:=$SIM_PROFILE" \
        "with_arm:=$WITH_ARM" \
        ${MEISTER_LAUNCH_ARGS:-} &
else
    echo "=== Mode: real robot (LD-D500: $MEISTAR_LIDAR_PORT / ESP32: $MEISTAR_SERIAL_PORT) ==="
    export MEISTAR_USE_SIM_TIME=false
    VISION_MODEL=""
    VISION_THREADS="4"
    VISION_BACKEND="onnx"
    VISION_RKNN="$WORKSPACE_ROOT/ros/install/umeonigiri_vision/share/umeonigiri_vision/models/yolov8n-zoo.rknn"
    # Prefer RKNN NPU model (see tools/rknn/README.md); fall back to ONNX CPU.
    if [ -f "$VISION_RKNN" ]; then
        VISION_BACKEND="npu"
        echo "=== Vision: NPU (RKNN yolov8n, 601/80 クラス) ==="
    fi
    if [ "$VISION_BACKEND" = "onnx" ] && \
       [ -f "$WORKSPACE_ROOT/ros/install/umeonigiri_vision/share/umeonigiri_vision/models/yolov8n-320.onnx" ]; then
        VISION_MODEL="$WORKSPACE_ROOT/ros/install/umeonigiri_vision/share/umeonigiri_vision/models/yolov8n-320.onnx"
        VISION_THREADS="2"
        echo "=== Vision: yolov8n-320 + 2 threads (10Hz eco) ==="
    elif [ "$VISION_BACKEND" = "onnx" ]; then
        echo "=== Vision: yolov8n-640 既定 (320 が無いため。5Hz 級) ==="
    fi
    ros2 launch umeonigiri_autonomy real_robot.launch.py \
        "serial_port:=$MEISTAR_SERIAL_PORT" "lidar_port:=$MEISTAR_LIDAR_PORT" \
        "vision_model:=$VISION_MODEL" "vision_threads:=$VISION_THREADS" \
        "vision_backend:=$VISION_BACKEND" &
fi
LAUNCH_PID=$!

START_MS=$(date +%s%3N)

# Launch RViz in parallel with Gazebo/Nav2 bringup so window init overlaps node startup.
if [ "${MEISTER_RVIZ:-1}" = "0" ]; then
    echo "=== RViz は MEISTER_RVIZ=0 のため起動しません (Web UI で地図と姿勢は見えます) ==="
else
    echo "=== RViz を並列起動します ==="
    "$WORKSPACE_ROOT/ros/src/umeonigiri_autonomy/scripts/rviz.sh" &
fi

if [ "$SIM" -eq 1 ]; then
    echo "=== Gazebo + SLAM + Nav2 の準備ができるまで待機中… ==="
    # Poll C++ webnav /api/status (5ms/req, no Python ros2 CLI or daemon startup overhead).
    READY=0
    WEBUI_SEEN=0
    for i in $(seq 1 600); do
      STATUS_JSON=$(curl -sf --max-time 0.5 http://127.0.0.1:8088/api/status 2>/dev/null || true)
      if [ -n "$STATUS_JSON" ]; then
        WEBUI_SEEN=1
      fi
      if echo "$STATUS_JSON" | grep -q '"nav2_ready":true'; then
        ELAPSED_MS=$(( $(date +%s%3N) - START_MS ))
        echo "   全システム準備完了 ($((ELAPSED_MS / 1000)).$(((ELAPSED_MS % 1000) / 100)) 秒)"
        READY=1
        break
      fi
      if [ $((i % 50)) -eq 0 ]; then
        echo "   待機中… $((i / 10))秒経過"
      fi
      sleep 0.1
    done
    if [ "$READY" -eq 0 ] && [ "$WEBUI_SEEN" -eq 0 ]; then
      # Nav2 の話ではなく Web UI 自体が上がっていない。原因を切り分けて出す。
      warn_webui_missing
    elif [ "$READY" -eq 0 ]; then
      echo "   警告: 60秒以内に Nav2 が準備完了になりませんでした。ログを確認してください。"
    fi
else
    echo "=== 実機センサ (LD-D500 /scan) の準備ができるまで待機中… (最大30秒) ==="
    for i in $(seq 1 30); do
      if timeout 3 ros2 topic list 2>/dev/null | grep -q '^/scan$'; then
        echo "   /scan 検出 ($i 秒)"
        break
      fi
      if [ "$i" -eq 30 ]; then
        echo "   警告: /scan が見つかりません。LD-D500 ($MEISTAR_LIDAR_PORT) の接続・権限(dialout)を確認してください。"
      fi
      sleep 1
    done
fi

# 実機モードは Web UI の待機をしないので、ここで一度だけ生存確認する。
if [ "$SIM" -ne 1 ]; then
    if ! curl -sf --max-time 1 http://127.0.0.1:8088/api/status >/dev/null 2>&1; then
        warn_webui_missing
    fi
fi

echo "------------------------------------------"
echo "起動完了！"
echo "- 手動操作: 別ターミナルで teleop を実行。"
echo "- 自動移動: RVizで '2D Nav Goal' を指定。"
echo "- Web UI: http://localhost:8088 で地図上に複数地点を指定して移動できます。"
echo "- 画像認識: /detection_imageをRVizで確認"
if [ "$SIM" -eq 1 ]; then
    echo "- ロボット目線カメラ: Gazebo映像を使用 (PCカメラはuse_pc_camera:=trueで切替可)"
else
    echo "- ロボット目線カメラ: PCカメラを使用 (/dev/video0)"
fi
echo "終了するには Ctrl+C を押してください。"
echo "------------------------------------------"

wait $LAUNCH_PID
