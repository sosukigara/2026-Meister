#!/usr/bin/env bash
# One-time Orange Pi 5 Max (RK3588) OS-level setup for Meister 2026.
# Usage: sudo ./scripts/setup_orangepi.sh [username]
set -euo pipefail

if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
  echo "ERROR: root 権限が必要です。sudo $0 を実行してください。" >&2
  exit 1
fi

TARGET_USER="${1:-${SUDO_USER:-so}}"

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
apt-get install -y librga-dev ninja-build ccache mold

echo "=== Done! Re-login (or reboot) to activate dialout group membership. ==="
