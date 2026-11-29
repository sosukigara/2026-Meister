#!/bin/bash
# オフライン動作に必要なローカルアセット (vosk.js と日本語軽量モデル .tar.gz) を取得する。
# 取得物は大容量のため git 管理外 (.gitignore 対象)。
# 使い方: ./tools/voice_cmd_proto/fetch_assets.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ASSETS_DIR="$HERE/assets"

VOSK_JS_URL="https://cdn.jsdelivr.net/npm/vosk-browser@0.0.8/dist/vosk.js"
VOSK_JS_OUT="$ASSETS_DIR/vosk.js"

MODEL_NAME="vosk-model-small-ja-0.22"
MODEL_ZIP_URL="https://alphacephei.com/vosk/models/${MODEL_NAME}.zip"
MODEL_TAR_OUT="$ASSETS_DIR/${MODEL_NAME}.tar.gz"

mkdir -p "$ASSETS_DIR"

if [ -s "$VOSK_JS_OUT" ]; then
  echo "already present: $VOSK_JS_OUT"
else
  echo "downloading vosk-browser@0.0.8 dist/vosk.js ..."
  curl -L --fail --progress-bar -o "${VOSK_JS_OUT}.tmp" "$VOSK_JS_URL"
  mv "${VOSK_JS_OUT}.tmp" "$VOSK_JS_OUT"
  ls -lh "$VOSK_JS_OUT"
fi

if [ -s "$MODEL_TAR_OUT" ]; then
  echo "already present: $MODEL_TAR_OUT"
else
  TMP_DIR="$(mktemp -d)"
  trap 'rm -rf "$TMP_DIR"' EXIT

  echo "downloading ${MODEL_NAME}.zip ..."
  curl -L --fail --progress-bar -o "$TMP_DIR/${MODEL_NAME}.zip" "$MODEL_ZIP_URL"

  echo "repacking zip -> tar.gz for vosk-browser ..."
  python3 -m zipfile -e "$TMP_DIR/${MODEL_NAME}.zip" "$TMP_DIR"
  if [ ! -f "$TMP_DIR/${MODEL_NAME}/am/final.mdl" ]; then
    echo "error: expected ${MODEL_NAME}/am/final.mdl inside downloaded archive" >&2
    exit 1
  fi

  tar -czf "${MODEL_TAR_OUT}.tmp" -C "$TMP_DIR" "$MODEL_NAME"
  mv "${MODEL_TAR_OUT}.tmp" "$MODEL_TAR_OUT"
  ls -lh "$MODEL_TAR_OUT"
fi

echo "done. Offline assets are ready under: $ASSETS_DIR"
