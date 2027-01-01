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
ACTUAL_SHA256="$(sha256sum "$TMP_FILE" | awk '{print $1}')"
if [ -n "${EXPECTED_SHA256:-}" ] && [ "$ACTUAL_SHA256" != "$EXPECTED_SHA256" ]; then
    echo "ERROR: SHA-256 mismatch for hand_landmarker.task (got $ACTUAL_SHA256, expected $EXPECTED_SHA256)" >&2
    exit 1
fi
mv "$TMP_FILE" "$ASSETS/hand_landmarker.task"
trap - EXIT
echo "sha256=$ACTUAL_SHA256"
ls -lh "$ASSETS/hand_landmarker.task"
