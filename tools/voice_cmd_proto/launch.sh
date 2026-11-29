#!/bin/bash
# オフライン音声指令プロトタイプを「起動 → ブラウザを開く → 終了時に後始末」まで一括で行う。
# 使い方: ./tools/voice_cmd_proto/launch.sh [port]   (既定: 8000)
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
PORT="${1:-8000}"
URL="http://localhost:${PORT}/"
SERVER_PID=""

cleanup() {
  if [ -n "$SERVER_PID" ] && kill -0 "$SERVER_PID" 2>/dev/null; then
    kill "$SERVER_PID" 2>/dev/null || true
    wait "$SERVER_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$HERE/serve.sh" "$PORT" &
SERVER_PID=$!

# ブラウザを開く前にサーバーが応答するまで待つ（最大10秒）。
READY=0
for _ in $(seq 1 50); do
  if ! kill -0 "$SERVER_PID" 2>/dev/null; then
    echo "error: サーバーが起動しませんでした（ポート ${PORT} が使用中？）" >&2
    exit 1
  fi
  if python3 -c 'import sys, urllib.request; urllib.request.urlopen(sys.argv[1], timeout=1).read(1)' "$URL" 2>/dev/null; then
    READY=1
    break
  fi
  sleep 0.2
done
if [ "$READY" -ne 1 ]; then
  echo "error: サーバーの応答を確認できませんでした: $URL" >&2
  exit 1
fi

echo "Serving $URL — Ctrl-C で終了します"
if ! python3 -m webbrowser -t "$URL"; then
  echo "warning: ブラウザを自動で開けませんでした。$URL を手動で開いてください。" >&2
fi

wait "$SERVER_PID"
