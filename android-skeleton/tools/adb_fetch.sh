#!/bin/bash
# Dump device state via ADB (devices, MeisterSkeleton logcat, screencap, battery).
# Usage: ./tools/adb_fetch.sh [output_dir]
set -euo pipefail

OUT="${1:-/tmp/meister-skeleton-adb-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$OUT"

if ! adb devices | grep -q $'\tdevice$'; then
    echo "ERROR: adb device が無い。USB 接続と USB デバッグを確認。" >&2
    adb devices | tee "$OUT/devices.txt"
    exit 1
fi
adb devices -l > "$OUT/devices.txt"

adb logcat -d MeisterSkeleton:I HandLandmarkerDetector:I '*:S' > "$OUT/logcat.txt" 2>/dev/null || true

adb exec-out screencap -p > "$OUT/screen.png"

adb shell dumpsys battery > "$OUT/battery.txt" 2>/dev/null || true

echo "saved to $OUT"
ls -lh "$OUT"
