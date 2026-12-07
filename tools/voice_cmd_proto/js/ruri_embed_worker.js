// Web Worker for offline Japanese Embedding NLU using sirasagi62/ruri-v3-30m-ONNX (q8, ~37MB).
// Pre-encodes all command prototypes once on startup and caches utterance classifications.

import { RURI_QUERY_PREFIX, flattenRuriPrototypes } from './ruri_prototypes.js';
import { RuriVectorScorer, l2NormalizeInPlace } from './ruri_scorer.js';

let pipelineFn = null;
let extractor = null;
let scorer = null;
let loadedModelId = null;
let loadedDevice = 'wasm';
let latestLoadSeq = 0;
let opQueue = Promise.resolve();

const CACHE_LIMIT = 256;
const embedCache = new Map();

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
  const mod = await import(libUrl);
  const { env, pipeline } = mod;
  env.allowRemoteModels = false;
  env.allowLocalModels = true;
  env.useBrowserCache = false;
  env.localModelPath = new URL('../assets/models/', import.meta.url).pathname;

  const ortBase = new URL('../assets/ort/', import.meta.url).href;
  env.backends.onnx.wasm.wasmPaths = {
    mjs: `${ortBase}ort-wasm-simd-threaded.asyncify.mjs`,
    wasm: `${ortBase}ort-wasm-simd-threaded.asyncify.wasm`,
  };
  const cores = typeof navigator !== 'undefined' && navigator.hardwareConcurrency ? navigator.hardwareConcurrency : 2;
  env.backends.onnx.wasm.numThreads = self.crossOriginIsolated ? Math.min(8, cores) : 1;
  pipelineFn = pipeline;
}

async function loadModel(modelId, preferWebGpu = true, mySeq = latestLoadSeq) {
  if (mySeq !== latestLoadSeq) return;
  await ensureTransformersLoaded();
  if (mySeq !== latestLoadSeq) return;
  const t0 = performance.now();
  if (extractor && scorer && loadedModelId === modelId) {
    self.postMessage({ type: 'ready', loadSeq: mySeq, modelId, device: loadedDevice, loadMs: 0 });
    return;
  }

  if (extractor && typeof extractor.dispose === 'function') {
    await extractor.dispose().catch(() => {});
  }
  extractor = null;
  scorer = null;
  loadedModelId = null;

  const useWebGpu = preferWebGpu && (await detectWebGpuAvailable());
  if (mySeq !== latestLoadSeq) return;
  const targetDevice = useWebGpu ? 'webgpu' : 'wasm';

  let nextExtractor = null;
  let nextDevice = targetDevice;
  try {
    nextExtractor = await pipelineFn('feature-extraction', modelId, {
      device: targetDevice,
      dtype: 'q8',
    });
  } catch (err) {
    if (mySeq !== latestLoadSeq) return;
    if (targetDevice !== 'webgpu') throw err;
    nextExtractor = await pipelineFn('feature-extraction', modelId, {
      device: 'wasm',
      dtype: 'q8',
    });
    nextDevice = 'wasm';
  }

  if (mySeq !== latestLoadSeq) {
    if (nextExtractor && typeof nextExtractor.dispose === 'function') {
      await nextExtractor.dispose().catch(() => {});
    }
    return;
  }

  // Batch-encode all command + chatter prototypes once into a contiguous Float32Array.
  const { texts, classIndices, numClasses } = flattenRuriPrototypes();
  const out = await nextExtractor(texts, { pooling: 'mean', normalize: true });
  if (mySeq !== latestLoadSeq) {
    if (nextExtractor && typeof nextExtractor.dispose === 'function') {
      await nextExtractor.dispose().catch(() => {});
    }
    return;
  }
  const dim = out.dims[out.dims.length - 1];
  const matrix = new Float32Array(out.data.length);
  matrix.set(out.data);
  for (let p = 0; p < classIndices.length; p += 1) {
    l2NormalizeInPlace(matrix, p * dim, dim);
  }

  extractor = nextExtractor;
  loadedDevice = nextDevice;
  scorer = new RuriVectorScorer(matrix, dim, classIndices, numClasses);
  loadedModelId = modelId;
  embedCache.clear();

  self.postMessage({
    type: 'ready',
    loadSeq: mySeq,
    modelId,
    device: loadedDevice,
    dim,
    loadMs: Math.round(performance.now() - t0),
  });
}

async function runClassify({ requestId, text, minScore, minMargin }) {
  if (!extractor || !scorer) {
    throw new Error('ruri-v3-30m-ONNX がまだ初期化されていません。');
  }

  const cached = embedCache.get(text);
  if (cached !== undefined) {
    embedCache.delete(text);
    embedCache.set(text, cached);
    self.postMessage({ type: 'result', requestId, match: cached, elapsedMs: 0 });
    return;
  }

  const t0 = performance.now();
  const out = await extractor(RURI_QUERY_PREFIX + text, {
    pooling: 'mean',
    normalize: true,
  });
  const vec = Float32Array.from(out.data);
  l2NormalizeInPlace(vec, 0, vec.length);
  const match = scorer.classify(vec, { minScore, minMargin });
  const elapsedMs = Math.round((performance.now() - t0) * 100) / 100;

  if (embedCache.size >= CACHE_LIMIT) {
    const oldest = embedCache.keys().next().value;
    embedCache.delete(oldest);
  }
  embedCache.set(text, match);

  self.postMessage({ type: 'result', requestId, match, elapsedMs });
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
        await loadModel(msg.modelId, msg.preferWebGpu !== false, seq);
      } else if (msg.type === 'classify') {
        await runClassify(msg);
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
