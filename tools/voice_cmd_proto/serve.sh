#!/bin/bash
# localhost で簡易HTTPサーバーを起動し、Chrome のマイク権限 (secure context) を通す。
# 使い方: ./tools/voice_cmd_proto/serve.sh [port]
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
PORT="${1:-8000}"

if [ ! -s "$HERE/assets/vosk.js" ] || [ ! -s "$HERE/assets/vosk-model-small-ja-0.22.tar.gz" ]; then
  echo "warning: オフラインアセットが未配置です。先に ./tools/voice_cmd_proto/fetch_assets.sh を実行してください。" >&2
fi

echo "Serving $HERE at http://localhost:${PORT}/"
exec python3 -m http.server "$PORT" --bind 127.0.0.1 --directory "$HERE"
