#!/usr/bin/env bash
# Lock USB camera auto-exposure & auto-white-balance via v4l2-ctl so arm shadows
# do not trigger false homography-parallax or Lab-threshold drift on the real robot.
# Usage: ./tools/vision/lock_camera_v4l2.sh [/dev/video0] [exposure_absolute] [wb_temp]
set -euo pipefail

DEV="${1:-/dev/video0}"
EXPOSURE="${2:-180}"
WB_TEMP="${3:-4600}"

if ! command -v v4l2-ctl >/dev/null 2>&1; then
  echo "v4l2-ctl not installed. Install with: sudo apt install -y v4l-utils" >&2
  exit 1
fi
if [ ! -e "$DEV" ]; then
  echo "Camera device not found: $DEV" >&2
  exit 1
fi
if ! [[ "$EXPOSURE" =~ ^[1-9][0-9]*$ ]]; then
  echo "Invalid exposure_absolute (expected positive integer): $EXPOSURE" >&2
  exit 1
fi
if ! [[ "$WB_TEMP" =~ ^[1-9][0-9]*$ ]]; then
  echo "Invalid wb_temp (expected positive integer): $WB_TEMP" >&2
  exit 1
fi

echo "Locking AE/AWB on $DEV (exposure=$EXPOSURE, wb_temp=$WB_TEMP)..."
FAIL=0
# 1 = Manual Mode on standard UVC cameras (EMEET C960)
v4l2-ctl -d "$DEV" -c auto_exposure=1 2>/dev/null || v4l2-ctl -d "$DEV" -c exposure_auto=1 2>/dev/null || { echo "Failed to lock auto_exposure" >&2; FAIL=1; }
v4l2-ctl -d "$DEV" -c exposure_time_absolute="$EXPOSURE" 2>/dev/null || v4l2-ctl -d "$DEV" -c exposure_absolute="$EXPOSURE" 2>/dev/null || { echo "Failed to set exposure" >&2; FAIL=1; }
v4l2-ctl -d "$DEV" -c white_balance_automatic=0 2>/dev/null || v4l2-ctl -d "$DEV" -c white_balance_temperature_auto=0 2>/dev/null || { echo "Failed to lock auto white balance" >&2; FAIL=1; }
v4l2-ctl -d "$DEV" -c white_balance_temperature="$WB_TEMP" 2>/dev/null || { echo "Failed to set white_balance_temperature" >&2; FAIL=1; }
v4l2-ctl -d "$DEV" -c backlight_compensation=0 2>/dev/null || true
echo "Current controls:"
v4l2-ctl -d "$DEV" --get-ctrl=auto_exposure,exposure_time_absolute,white_balance_automatic,white_balance_temperature 2>/dev/null || true
exit "$FAIL"
