#!/usr/bin/env bash
# One-time Orange Pi 5 Max (RK3588) OS-level setup for Meister 2026.
# Usage: sudo ./scripts/setup_orangepi.sh [username]
set -euo pipefail

if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
  echo "ERROR: root 権限が必要です。sudo $0 を実行してください。" >&2
  exit 1
fi

TARGET_USER="${1:-${SUDO_USER:-so}}"
if [[ ! "$TARGET_USER" =~ ^[a-z_][a-z0-9_-]*[$]?$ ]] || ! id -u "$TARGET_USER" >/dev/null 2>&1; then
  echo "ERROR: Invalid or unknown user: $TARGET_USER" >&2
  exit 1
fi

echo "=== 1. Add $TARGET_USER to dialout group (ESP32 / LD-D500 / M5Stack IMU serial access) ==="
if id -nG "$TARGET_USER" | tr ' ' '\n' | grep -qx dialout; then
  echo "  -> $TARGET_USER is already in dialout"
else
  usermod -aG dialout "$TARGET_USER"
  echo "  -> Added $TARGET_USER to dialout (re-login required for active shells)"
fi

echo "=== 2. Disable conflicting cups / cups-browsed services (saves ~40-60% CPU idle load) ==="
systemctl disable --now cups-browsed cups 2>/dev/null || true
if command -v snap >/dev/null 2>&1 && snap list cups >/dev/null 2>&1; then
  snap stop --disable cups 2>/dev/null || true
fi

echo "=== 3. Install RK3588 RGA & fast-build toolchain (librga-dev, ninja-build, ccache, mold) ==="
apt-get update
apt-get install -y librga-dev ninja-build ccache mold curl

echo "=== 4. Ensure librknnrt 2.x + headers (enables rknn_mem_sync DMA zero-copy) ==="
if [[ "$(uname -m)" != "aarch64" ]]; then
  echo "  -> Skipping librknnrt install (architecture is $(uname -m), not aarch64)"
elif ! grep -q "rknn_mem_sync" /usr/local/include/rknn/rknn_api.h 2>/dev/null; then
  RKNN_TOOLKIT_TAG="${RKNN_TOOLKIT_TAG:-v2.3.0}"
  if [[ ! "$RKNN_TOOLKIT_TAG" =~ ^v[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
    echo "ERROR: Invalid RKNN_TOOLKIT_TAG: $RKNN_TOOLKIT_TAG (expected vX.Y.Z)" >&2
    exit 1
  fi
  RKNN_RAW="https://raw.githubusercontent.com/airockchip/rknn-toolkit2/${RKNN_TOOLKIT_TAG}/rknpu2/runtime/Linux/librknn_api"
  TMP_RKNN="$(mktemp -d)"
  trap 'rm -rf "$TMP_RKNN"' EXIT
  curl -fsSL -o "$TMP_RKNN/librknnrt.so" "$RKNN_RAW/aarch64/librknnrt.so"
  if [[ -n "${RKNN_SHA256:-}" ]]; then
    echo "${RKNN_SHA256}  $TMP_RKNN/librknnrt.so" | sha256sum -c -
  fi
  curl -fsSL -o "$TMP_RKNN/rknn_api.h" "$RKNN_RAW/include/rknn_api.h"
  curl -fsSL -o "$TMP_RKNN/rknn_matmul_api.h" "$RKNN_RAW/include/rknn_matmul_api.h"
  curl -fsSL -o "$TMP_RKNN/rknn_custom_op.h" "$RKNN_RAW/include/rknn_custom_op.h"
  if [[ -f /usr/lib/librknnrt.so && ! -f /usr/lib/librknnrt.so.1.x.bak ]]; then
    cp -a /usr/lib/librknnrt.so /usr/lib/librknnrt.so.1.x.bak
  fi
  install -m 644 "$TMP_RKNN/librknnrt.so" /usr/lib/librknnrt.so
  install -d -m 755 /usr/local/include/rknn
  install -m 644 "$TMP_RKNN/rknn_api.h" /usr/local/include/rknn/rknn_api.h
  install -m 644 "$TMP_RKNN/rknn_matmul_api.h" /usr/local/include/rknn/rknn_matmul_api.h
  install -m 644 "$TMP_RKNN/rknn_custom_op.h" /usr/local/include/rknn/rknn_custom_op.h
  ldconfig
  echo "  -> Installed librknnrt 2.x + headers"
else
  echo "  -> librknnrt 2.x headers already present"
fi

echo "=== 5. Raise file descriptor (nofile=65536) and inotify watch limits for ROS 2 / FastDDS ==="
cat > /etc/security/limits.d/99-meister.conf <<EOF
${TARGET_USER} soft nofile 65536
${TARGET_USER} hard nofile 1048576
EOF
cat > /etc/sysctl.d/99-meister.conf <<EOF
fs.inotify.max_user_watches = 524288
EOF
sysctl --system >/dev/null 2>&1 || sysctl -w fs.inotify.max_user_watches=524288 >/dev/null 2>&1 || true

echo "=== Done! Re-login (or reboot) to activate dialout group and nofile limits. ==="
