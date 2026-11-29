#!/bin/bash
# 完全オフライン動作に必要なローカルアセット (Transformers.js + ONNX Runtime Web WASM + Whisper ONNX) を取得する。
# 取得物は大容量のため git 管理外 (.gitignore 対象)。
# 使い方:
#   ./tools/voice_cmd_proto/fetch_assets.sh          # whisper-base (既定・高精度 約73MB)
#   ./tools/voice_cmd_proto/fetch_assets.sh --tiny   # whisper-tiny (高速軽量 約41MB)
#   ./tools/voice_cmd_proto/fetch_assets.sh --all    # 両方取得
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ASSETS_DIR="$HERE/assets"
ORT_DIR="$ASSETS_DIR/ort"

TFJS_VER="4.3.2"
ORT_VER="1.31.0-dev.20260914-8d85527a0"

TFJS_URL="https://cdn.jsdelivr.net/npm/@huggingface/transformers@${TFJS_VER}/dist/transformers.min.js"
ORT_BASE="https://cdn.jsdelivr.net/npm/onnxruntime-web@${ORT_VER}/dist"

fetch_file() {
  local url="$1"
  local out="$2"
  mkdir -p "$(dirname "$out")"
  if [ -s "$out" ]; then
    echo "already present: $out"
    return 0
  fi
  echo "downloading: $out"
  curl -L --fail --progress-bar -o "${out}.tmp" "$url"
  mv "${out}.tmp" "$out"
}

fetch_whisper_model() {
  local model_id="$1"
  local hf_base="https://huggingface.co/onnx-community/${model_id}/resolve/main"
  local model_dir="$ASSETS_DIR/models/${model_id}"

  local json_files=(
    "config.json"
    "generation_config.json"
    "preprocessor_config.json"
    "tokenizer.json"
    "tokenizer_config.json"
    "normalizer.json"
    "special_tokens_map.json"
    "added_tokens.json"
    "vocab.json"
    "merges.txt"
    "quantize_config.json"
  )
  for f in "${json_files[@]}"; do
    fetch_file "${hf_base}/${f}" "${model_dir}/${f}"
  done

  fetch_file "${hf_base}/onnx/encoder_model_quantized.onnx" "${model_dir}/onnx/encoder_model_quantized.onnx"
  fetch_file "${hf_base}/onnx/decoder_model_merged_quantized.onnx" "${model_dir}/onnx/decoder_model_merged_quantized.onnx"
}

fetch_file "$TFJS_URL" "$ASSETS_DIR/transformers.min.js"
fetch_file "${ORT_BASE}/ort-wasm-simd-threaded.asyncify.mjs" "$ORT_DIR/ort-wasm-simd-threaded.asyncify.mjs"
fetch_file "${ORT_BASE}/ort-wasm-simd-threaded.asyncify.wasm" "$ORT_DIR/ort-wasm-simd-threaded.asyncify.wasm"

case "${1:-}" in
  --tiny)
    fetch_whisper_model "whisper-tiny"
    ;;
  --all)
    fetch_whisper_model "whisper-base"
    fetch_whisper_model "whisper-tiny"
    ;;
  ""|--base)
    fetch_whisper_model "whisper-base"
    ;;
  *)
    echo "usage: $0 [--base | --tiny | --all]" >&2
    exit 1
    ;;
esac

echo "done. Offline Whisper assets are ready under: $ASSETS_DIR"
