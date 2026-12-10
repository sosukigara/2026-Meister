#!/bin/bash
# Serve static files on localhost with COOP/COEP headers for multi-threaded WASM and mic access.
# Usage: ./tools/voice_cmd_proto/serve.sh [port]
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
PORT="${1:-8000}"
if ! [[ "$PORT" =~ ^[0-9]+$ ]] || [ "$PORT" -lt 1 ] || [ "$PORT" -gt 65535 ]; then
  echo "usage: $0 [port (1-65535)]" >&2
  exit 1
fi

if [ ! -s "$HERE/assets/transformers.min.js" ]; then
  echo "warning: オフラインアセットが未配置です。先に ./tools/voice_cmd_proto/fetch_assets.sh を実行してください。" >&2
fi

echo "Serving $HERE at http://localhost:${PORT}/ (COOP/COEP enabled for multi-threaded WASM)"
exec python3 - "$PORT" "$HERE" << 'PYEOF'
import functools
import http.server
import sys

port = int(sys.argv[1])
directory = sys.argv[2]

class OfflineWasmHandler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {
        **http.server.SimpleHTTPRequestHandler.extensions_map,
        '.mjs': 'application/javascript',
        '.js': 'application/javascript',
        '.wasm': 'application/wasm',
        '.onnx': 'application/octet-stream',
    }

    def end_headers(self):
        # Enables SharedArrayBuffer for multi-threaded ONNX Runtime Web WASM.
        self.send_header('Cross-Origin-Opener-Policy', 'same-origin')
        self.send_header('Cross-Origin-Embedder-Policy', 'require-corp')
        super().end_headers()

handler = functools.partial(OfflineWasmHandler, directory=directory)
http.server.ThreadingHTTPServer(('127.0.0.1', port), handler).serve_forever()
PYEOF
