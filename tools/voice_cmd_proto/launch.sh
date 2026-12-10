#!/bin/bash
# Launch offline voice command prototype server, open browser, and clean up on exit.
# Usage: ./tools/voice_cmd_proto/launch.sh [port]  (default: 8000, probes next 20 ports)
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REQUESTED_PORT="${1:-8000}"
if ! [[ "$REQUESTED_PORT" =~ ^[0-9]+$ ]] || [ "$REQUESTED_PORT" -lt 1 ] || [ "$REQUESTED_PORT" -gt 65535 ]; then
  echo "usage: $0 [port (1-65535)]" >&2
  exit 1
fi
MAX_TRIES=20
SERVER_PID=""
SERVER_LOG="$(mktemp)"
URL=""

cleanup() {
  trap - INT TERM EXIT
  if [ -n "$SERVER_PID" ] && kill -0 "$SERVER_PID" 2>/dev/null; then
    kill "$SERVER_PID" 2>/dev/null || true
    wait "$SERVER_PID" 2>/dev/null || true
  fi
  rm -f "$SERVER_LOG"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

PORT=""
for offset in $(seq 0 $((MAX_TRIES - 1))); do
  candidate=$((REQUESTED_PORT + offset))
  if [ "$candidate" -gt 65535 ]; then
    break
  fi
  if ! python3 -c 'import socket,sys; s=socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(("127.0.0.1", int(sys.argv[1]))); s.close()' "$candidate" 2>/dev/null; then
    continue
  fi

  "$HERE/serve.sh" "$candidate" >"$SERVER_LOG" 2>&1 &
  SERVER_PID=$!

  READY=0
  for _ in $(seq 1 50); do
    if ! kill -0 "$SERVER_PID" 2>/dev/null; then
      break
    fi
    if python3 -c 'import sys, urllib.request; urllib.request.urlopen(sys.argv[1], timeout=1).read(1)' "http://127.0.0.1:${candidate}/" 2>/dev/null; then
      READY=1
      break
    fi
    sleep 0.2
  done

  if [ "$READY" -eq 1 ]; then
    PORT=$candidate
    break
  fi

  kill "$SERVER_PID" 2>/dev/null || true
  wait "$SERVER_PID" 2>/dev/null || true
  SERVER_PID=""
done

if [ -z "$PORT" ]; then
  echo "error: ポート ${REQUESTED_PORT} から ${MAX_TRIES} 件すべて使用中か起動失敗しました" >&2
  cat "$SERVER_LOG" >&2 || true
  exit 1
fi

URL="http://localhost:${PORT}/"
if [ "$PORT" -ne "$REQUESTED_PORT" ]; then
  echo "ポート ${REQUESTED_PORT} は使用中のため ${PORT} を使用します"
fi
echo "Serving $URL — Ctrl-C で終了します"
if ! python3 -m webbrowser -t "$URL"; then
  echo "warning: ブラウザを自動で開けませんでした。$URL を手動で開いてください。" >&2
fi

wait "$SERVER_PID"
