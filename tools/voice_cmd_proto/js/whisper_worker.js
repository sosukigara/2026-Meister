// Web Worker for offline Whisper via @huggingface/transformers (no remote requests).

let pipelineFn = null;
let transcriber = null;
let loadedModelId = null;
let transformerEnv = null;

// Known Whisper Japanese hallucinations emitted on near-silent audio.
const SILENCE_HALLUCINATIONS = new Set([
  'ご視聴ありがとうございました',
  'ご視聴ありがとうございました。',
  'ありがとうございました',
  'ありがとうございました。',
  'お疲れ様でした',
  'お疲れ様でした。',
  '字幕',
  'ん',
]);

async function ensureTransformersLoaded() {
  if (pipelineFn) return;
  const libUrl = new URL('../assets/transformers.min.js', import.meta.url).href;
  let mod;
  try {
    mod = await import(libUrl);
  } catch (err) {
    throw new Error(
      `ローカルの assets/transformers.min.js を読み込めません。./tools/voice_cmd_proto/fetch_assets.sh を実行してください。(${err.message})`
    );
  }

  const { env, pipeline } = mod;
  transformerEnv = env;
  env.allowRemoteModels = false;
  env.allowLocalModels = true;
  // Avoid stale Cache API errors when switching local offline model directories.
  env.useBrowserCache = false;
  // 完全 URL にすると transformers.js がローカル存在チェックを飛ばし、
  // allowRemoteModels=false のまま tokenizer / processor が null になる。
  env.localModelPath = new URL('../assets/models/', import.meta.url).pathname;

  const ortBase = new URL('../assets/ort/', import.meta.url).href;
  env.backends.onnx.wasm.wasmPaths = {
    mjs: `${ortBase}ort-wasm-simd-threaded.asyncify.mjs`,
    wasm: `${ortBase}ort-wasm-simd-threaded.asyncify.wasm`,
  };
  // Enable multi-threaded WASM when served with COOP/COEP headers; fall back to 1 thread on plain http.server.
  const cores = typeof navigator !== 'undefined' && navigator.hardwareConcurrency ? navigator.hardwareConcurrency : 2;
  env.backends.onnx.wasm.numThreads = self.crossOriginIsolated ? Math.min(4, cores) : 1;

  pipelineFn = pipeline;
}

async function loadModel(modelId) {
  await ensureTransformersLoaded();
  const loadStartedAt = performance.now();
  if (transcriber && loadedModelId === modelId) {
    self.postMessage({
      type: 'ready',
      modelId,
      threaded: Boolean(self.crossOriginIsolated),
      loadMs: Math.round(performance.now() - loadStartedAt),
      threads: transformerEnv?.backends?.onnx?.wasm?.numThreads ?? 1,
    });
    return;
  }

  if (transcriber && typeof transcriber.dispose === 'function') {
    await transcriber.dispose().catch(() => {});
  }
  transcriber = null;
  loadedModelId = null;

  self.postMessage({
    type: 'progress',
    message: `ローカルモデル (${modelId}) を初期化中...`,
  });

  transcriber = await pipelineFn('automatic-speech-recognition', modelId, {
    device: 'wasm',
    dtype: 'q8',
    progress_callback: (info) => {
      if (info && info.status === 'progress' && typeof info.progress === 'number') {
        self.postMessage({
          type: 'progress',
          message: `${info.file || modelId} 読込中 (${Math.round(info.progress)}%)`,
        });
      }
    },
  });
  loadedModelId = modelId;

  self.postMessage({
    type: 'ready',
    modelId,
    threaded: Boolean(self.crossOriginIsolated),
    loadMs: Math.round(performance.now() - loadStartedAt),
    threads: transformerEnv?.backends?.onnx?.wasm?.numThreads ?? 1,
  });
}

async function runTranscribe({ audio, requestId, isPartial }) {
  if (!transcriber) {
    throw new Error('Whisperモデルがまだ初期化されていません。');
  }
  const t0 = performance.now();
  const output = await transcriber(audio, {
    language: 'japanese',
    task: 'transcribe',
    return_timestamps: false,
    chunk_length_s: 30,
  });
  const elapsedMs = Math.round(performance.now() - t0);
  let text = (output && typeof output.text === 'string' ? output.text : '').trim();
  if (SILENCE_HALLUCINATIONS.has(text)) {
    text = '';
  }

  self.postMessage({
    type: isPartial ? 'partial' : 'final',
    requestId,
    text,
    elapsedMs,
  });
}

self.onmessage = async (event) => {
  const msg = event.data;
  if (!msg) return;
  try {
    if (msg.type === 'load') {
      await loadModel(msg.modelId);
    } else if (msg.type === 'transcribe') {
      await runTranscribe(msg);
    }
  } catch (err) {
    self.postMessage({
      type: 'error',
      requestId: msg.requestId,
      message: err instanceof Error ? err.message : String(err),
    });
  }
};
