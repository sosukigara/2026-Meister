// Web Worker for fast offline Whisper via @huggingface/transformers (WebGPU auto + WASM fallback).

let pipelineFn = null;
let transcriber = null;
let loadedModelId = null;
let loadedDevice = 'wasm';
let cachedPromptIds = null;
let transformerEnv = null;
let latestLoadSeq = 0;
let opQueue = Promise.resolve();

// Known Whisper Japanese hallucinations emitted on near-silent audio.
const SILENCE_HALLUCINATIONS = new Set([
  'ご視聴ありがとうございました',
  'ご視聴ありがとうございました。',
  'ありがとうございました',
  'ありがとうございました。',
  'お疲れ様でした',
  'お疲れ様でした。',
  'チャンネル登録お願いします',
  'チャンネル登録お願いします。',
  '字幕',
  '字幕作成',
  '音楽',
  'ん',
  'はい',
  'はい。',
]);

function isHallucination(text) {
  if (!text) return true;
  if (SILENCE_HALLUCINATIONS.has(text)) return true;
  if (/(.)\1{6,}/.test(text)) return true;
  if (/(.{2,8})\1{3,}/.test(text)) return true;
  return false;
}

async function detectWebGpuAvailable() {
  if (typeof navigator === 'undefined' || !navigator.gpu) return false;
  try {
    const adapter = await navigator.gpu.requestAdapter();
    return Boolean(adapter);
  } catch (_) {
    return false;
  }
}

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
  env.useBrowserCache = false;
  env.localModelPath = new URL('../assets/models/', import.meta.url).pathname;

  const ortBase = new URL('../assets/ort/', import.meta.url).href;
  env.backends.onnx.wasm.wasmPaths = {
    mjs: `${ortBase}ort-wasm-simd-threaded.asyncify.mjs`,
    wasm: `${ortBase}ort-wasm-simd-threaded.asyncify.wasm`,
  };
  // Use up to 8 SIMD WASM threads when crossOriginIsolated is active.
  const cores = typeof navigator !== 'undefined' && navigator.hardwareConcurrency ? navigator.hardwareConcurrency : 2;
  env.backends.onnx.wasm.numThreads = self.crossOriginIsolated ? Math.min(8, cores) : 1;

  pipelineFn = pipeline;
}

function buildPromptIds(pipe, initialPrompt) {
  if (!initialPrompt || !pipe?.tokenizer) return null;
  try {
    if (typeof pipe.tokenizer.get_prompt_ids === 'function') {
      return pipe.tokenizer.get_prompt_ids(initialPrompt);
    }
  } catch (_) {
    return null;
  }
  return null;
}

async function loadModel(modelId, options = {}) {
  const mySeq = options.loadSeq ?? latestLoadSeq;
  if (mySeq !== latestLoadSeq) return;
  await ensureTransformersLoaded();
  if (mySeq !== latestLoadSeq) return;
  const loadStartedAt = performance.now();
  const initialPrompt = typeof options.initialPrompt === 'string' ? options.initialPrompt : '';
  const preferWebGpu = options.preferWebGpu !== false;

  if (transcriber && loadedModelId === modelId) {
    self.postMessage({
      type: 'ready',
      loadSeq: mySeq,
      modelId,
      device: loadedDevice,
      threaded: Boolean(self.crossOriginIsolated),
      loadMs: Math.round(performance.now() - loadStartedAt),
      threads: transformerEnv?.backends?.onnx?.wasm?.numThreads ?? 1,
      promptBiased: Boolean(cachedPromptIds),
    });
    return;
  }

  if (transcriber && typeof transcriber.dispose === 'function') {
    await transcriber.dispose().catch(() => {});
  }
  transcriber = null;
  loadedModelId = null;
  cachedPromptIds = null;

  const useWebGpu = preferWebGpu && (await detectWebGpuAvailable());
  if (mySeq !== latestLoadSeq) return;
  const targetDevice = useWebGpu ? 'webgpu' : 'wasm';

  self.postMessage({
    type: 'progress',
    message: `ローカルモデル (${modelId} / ${targetDevice.toUpperCase()}) を初期化中...`,
  });

  const progressCb = (info) => {
    if (mySeq !== latestLoadSeq) return;
    if (info && info.status === 'progress' && typeof info.progress === 'number') {
      self.postMessage({
        type: 'progress',
        message: `${info.file || modelId} 読込中 (${Math.round(info.progress)}%)`,
      });
    }
  };

  let nextTranscriber = null;
  let nextDevice = targetDevice;
  try {
    nextTranscriber = await pipelineFn('automatic-speech-recognition', modelId, {
      device: targetDevice,
      dtype: 'q8',
      progress_callback: progressCb,
    });
  } catch (gpuErr) {
    if (mySeq !== latestLoadSeq) return;
    if (targetDevice !== 'webgpu') throw gpuErr;
    self.postMessage({
      type: 'progress',
      message: 'WebGPU初期化に失敗したためWASMへフォールバック中...',
    });
    nextTranscriber = await pipelineFn('automatic-speech-recognition', modelId, {
      device: 'wasm',
      dtype: 'q8',
      progress_callback: progressCb,
    });
    nextDevice = 'wasm';
  }

  if (mySeq !== latestLoadSeq) {
    if (nextTranscriber && typeof nextTranscriber.dispose === 'function') {
      await nextTranscriber.dispose().catch(() => {});
    }
    return;
  }

  transcriber = nextTranscriber;
  loadedDevice = nextDevice;
  loadedModelId = modelId;
  cachedPromptIds = buildPromptIds(transcriber, initialPrompt);

  self.postMessage({
    type: 'ready',
    loadSeq: mySeq,
    modelId,
    device: loadedDevice,
    threaded: Boolean(self.crossOriginIsolated),
    loadMs: Math.round(performance.now() - loadStartedAt),
    threads: transformerEnv?.backends?.onnx?.wasm?.numThreads ?? 1,
    promptBiased: Boolean(cachedPromptIds),
  });
}

async function runTranscribe({ audio, requestId, isPartial, maxNewTokens }) {
  if (!transcriber) {
    throw new Error('Whisperモデルがまだ初期化されていません。');
  }
  // Skip negligible clips (<0.2s @ 16kHz) immediately without invoking ONNX.
  if (!audio || audio.length < 3200) {
    self.postMessage({ type: isPartial ? 'partial' : 'final', requestId, text: '', elapsedMs: 0 });
    return;
  }

  const t0 = performance.now();
  const genOptions = {
    language: 'japanese',
    task: 'transcribe',
    return_timestamps: false,
    chunk_length_s: 30,
    num_beams: 1,
    temperature: 0,
    no_repeat_ngram_size: 3,
    max_new_tokens: Number.isFinite(maxNewTokens) ? maxNewTokens : (isPartial ? 24 : 48),
  };
  if (cachedPromptIds) {
    genOptions.prompt_ids = cachedPromptIds;
  }

  let output;
  try {
    output = await transcriber(audio, genOptions);
  } catch (err) {
    if (genOptions.prompt_ids) {
      cachedPromptIds = null;
      delete genOptions.prompt_ids;
      output = await transcriber(audio, genOptions);
    } else {
      throw err;
    }
  }

  const elapsedMs = Math.round(performance.now() - t0);
  let text = (output && typeof output.text === 'string' ? output.text : '').trim();
  if (isHallucination(text)) {
    text = '';
  }

  self.postMessage({
    type: isPartial ? 'partial' : 'final',
    requestId,
    text,
    elapsedMs,
  });
}

self.onmessage = (event) => {
  const msg = event.data;
  if (!msg) return;
  let seq;
  if (msg.type === 'load') {
    seq = msg.loadSeq ?? (latestLoadSeq + 1);
    if (seq > latestLoadSeq) latestLoadSeq = seq;
  }
  opQueue = opQueue.then(async () => {
    try {
      if (msg.type === 'load') {
        await loadModel(msg.modelId, {
          loadSeq: seq,
          initialPrompt: msg.initialPrompt,
          preferWebGpu: msg.preferWebGpu,
        });
      } else if (msg.type === 'transcribe') {
        await runTranscribe(msg);
      }
    } catch (err) {
      self.postMessage({
        type: 'error',
        loadSeq: msg.type === 'load' ? seq : undefined,
        requestId: msg.requestId,
        message: err instanceof Error ? err.message : String(err),
      });
    }
  });
};
