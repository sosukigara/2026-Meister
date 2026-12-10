#!/bin/bash
# Fetch offline assets (Transformers.js, ORT Web WASM, Whisper ONNX, ruri-v3-30m-ONNX) into assets/ (gitignored).
# Usage: ./tools/voice_cmd_proto/fetch_assets.sh [--base | --small | --kotoba | --tiny | --ruri | --all]
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ASSETS_DIR="$HERE/assets"
ORT_DIR="$ASSETS_DIR/ort"

TFJS_VER="4.3.2"
ORT_VER="1.31.0-dev.20260914-8d85527a0"

TFJS_URL="https://cdn.jsdelivr.net/npm/@huggingface/transformers@${TFJS_VER}/dist/transformers.min.js"
ORT_BASE="https://cdn.jsdelivr.net/npm/onnxruntime-web@${ORT_VER}/dist"
CURRENT_TMP=""

cleanup_tmp() {
  if [ -n "$CURRENT_TMP" ]; then
    rm -f "$CURRENT_TMP"
    CURRENT_TMP=""
  fi
}
trap cleanup_tmp EXIT
trap 'cleanup_tmp; exit 130' INT
trap 'cleanup_tmp; exit 143' TERM

fetch_file() {
  local url="$1"
  local out="$2"
  local optional="${3:-0}"
  mkdir -p "$(dirname "$out")"
  if [ -s "$out" ]; then
    echo "already present: $out"
    return 0
  fi
  echo "downloading: $out"
  CURRENT_TMP="${out}.tmp"
  if ! curl -L --fail --progress-bar -o "$CURRENT_TMP" "$url"; then
    rm -f "$CURRENT_TMP"
    CURRENT_TMP=""
    if [ "$optional" = "1" ]; then
      echo "skipped optional: $url"
      return 0
    fi
    return 1
  fi
  mv "$CURRENT_TMP" "$out"
  CURRENT_TMP=""
}

fetch_whisper_model() {
  local model_id="$1"
  local hf_base="https://huggingface.co/onnx-community/${model_id}/resolve/main"
  local model_dir="$ASSETS_DIR/models/${model_id}"

  local required_json=(
    "config.json"
    "generation_config.json"
    "preprocessor_config.json"
    "tokenizer.json"
    "tokenizer_config.json"
  )
  local optional_json=(
    "normalizer.json"
    "special_tokens_map.json"
    "added_tokens.json"
    "vocab.json"
    "merges.txt"
    "quantize_config.json"
  )
  for f in "${required_json[@]}"; do
    fetch_file "${hf_base}/${f}" "${model_dir}/${f}" 0
  done
  for f in "${optional_json[@]}"; do
    fetch_file "${hf_base}/${f}" "${model_dir}/${f}" 1
  done

  fetch_file "${hf_base}/onnx/encoder_model_quantized.onnx" "${model_dir}/onnx/encoder_model_quantized.onnx" 0
  fetch_file "${hf_base}/onnx/decoder_model_merged_quantized.onnx" "${model_dir}/onnx/decoder_model_merged_quantized.onnx" 0
}

fetch_ruri_model() {
  local model_id="ruri-v3-30m-ONNX"
  local hf_base="https://huggingface.co/sirasagi62/${model_id}/resolve/main"
  local model_dir="$ASSETS_DIR/models/${model_id}"

  local required_files=(
    "config.json"
    "tokenizer.json"
    "tokenizer_config.json"
    "onnx/model_quantized.onnx"
  )
  local optional_files=(
    "tokenizer.model"
    "special_tokens_map.json"
    "quantize_config.json"
  )
  for f in "${required_files[@]}"; do
    fetch_file "${hf_base}/${f}" "${model_dir}/${f}" 0
  done
  for f in "${optional_files[@]}"; do
    fetch_file "${hf_base}/${f}" "${model_dir}/${f}" 1
  done
}

fetch_file "$TFJS_URL" "$ASSETS_DIR/transformers.min.js"
fetch_file "${ORT_BASE}/ort-wasm-simd-threaded.asyncify.mjs" "$ORT_DIR/ort-wasm-simd-threaded.asyncify.mjs"
fetch_file "${ORT_BASE}/ort-wasm-simd-threaded.asyncify.wasm" "$ORT_DIR/ort-wasm-simd-threaded.asyncify.wasm"

case "${1:-}" in
  --tiny)
    fetch_whisper_model "whisper-tiny"
    fetch_ruri_model
    ;;
  --small)
    fetch_whisper_model "whisper-small"
    fetch_ruri_model
    ;;
  --kotoba)
    fetch_whisper_model "kotoba-whisper-v2.2-ONNX"
    fetch_ruri_model
    ;;
  --ruri)
    fetch_ruri_model
    ;;
  --all)
    fetch_whisper_model "whisper-base"
    fetch_whisper_model "whisper-small"
    fetch_whisper_model "kotoba-whisper-v2.2-ONNX"
    fetch_whisper_model "whisper-tiny"
    fetch_ruri_model
    ;;
  ""|--base)
    fetch_whisper_model "whisper-base"
    fetch_ruri_model
    ;;
  *)
    echo "usage: $0 [--base | --small | --kotoba | --tiny | --ruri | --all]" >&2
    exit 1
    ;;
esac

echo "done. Offline Whisper + ruri-v3-30m-ONNX assets are ready under: $ASSETS_DIR"
