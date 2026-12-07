#!/bin/bash
# Download MediaPipe hand_landmarker.task into assets/ (gitignored).
# Usage: ./tools/fetch_model.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ASSETS="$HERE/../app/src/main/assets"
URL="https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task"

mkdir -p "$ASSETS"
if [ -s "$ASSETS/hand_landmarker.task" ]; then
    echo "already present: $ASSETS/hand_landmarker.task"
    exit 0
fi
TMP_FILE="$ASSETS/hand_landmarker.task.tmp"
trap 'rm -f "$TMP_FILE"' EXIT
curl -L --fail -o "$TMP_FILE" "$URL"
mv "$TMP_FILE" "$ASSETS/hand_landmarker.task"
trap - EXIT
ls -lh "$ASSETS/hand_landmarker.task"
