import { CONFIG } from './config.js';
import { buildCommandForResolvedIntent, parseCommand } from './nlu.js';

// Fast browser NLU orchestrator:
// Tier 1: Deterministic rule + fuzzy + self-correction (<0.02ms, 0ms on cache hit)
// Tier 2: sirasagi62/ruri-v3-30m-ONNX semantic embedding fallback (runs only when Tier 1 returns unknown/low-conf)
export class RuriHybridNlu {
  constructor({ onStatus } = {}) {
    this.onStatus = onStatus || (() => {});
    this.worker = null;
    this.isReady = false;
    this.device = 'none';
    this.loadMs = 0;
    this.loadSeq = 0;
    this.requestSeq = 0;
    this.pending = new Map();
  }

  async init(modelId = CONFIG.ruriModelId) {
    const myLoadSeq = ++this.loadSeq;
    const cfgUrl = new URL(`./assets/models/${modelId}/config.json`, window.location.href).href;
    const resp = await fetch(cfgUrl, { method: 'HEAD' }).catch(() => null);
    // Abort before creating a Worker if dispose() or a newer init() ran while fetching.
    if (myLoadSeq !== this.loadSeq) {
      return false;
    }
    if (!resp || !resp.ok) {
      this.isReady = false;
      this.device = 'none';
      return false;
    }

    if (!this.worker) {
      const workerUrl = new URL(CONFIG.ruriWorkerUrl, window.location.href).href;
      this.worker = new Worker(workerUrl, { type: 'module' });
      this.worker.onmessage = (e) => this._onWorkerMessage(e.data);
      this.worker.onerror = () => {
        this.isReady = false;
        if (this._loadResolve) {
          this._loadResolve(false);
          this._loadResolve = null;
        }
        for (const [, entry] of this.pending) {
          entry.resolve(null);
        }
        this.pending.clear();
      };
    }

    return new Promise((resolve) => {
      if (this._loadResolve) {
        this._loadResolve(false);
      }
      this._loadResolve = resolve;
      this.worker.postMessage({
        type: 'load',
        loadSeq: myLoadSeq,
        modelId,
        preferWebGpu: CONFIG.preferWebGpu,
      });
    });
  }

  _onWorkerMessage(msg) {
    if (!msg) return;
    if (msg.type === 'ready') {
      if (msg.loadSeq !== undefined && msg.loadSeq !== this.loadSeq) return;
      this.isReady = true;
      this.device = msg.device || 'wasm';
      this.loadMs = Number(msg.loadMs) || 0;
      this.onStatus('ready', `ruri-v3-30m 待機中 (${this.device.toUpperCase()} / ${this.loadMs}ms)`);
      if (this._loadResolve) {
        this._loadResolve(true);
        this._loadResolve = null;
      }
      return;
    }
    if (msg.type === 'result' && this.pending.has(msg.requestId)) {
      const { resolve } = this.pending.get(msg.requestId);
      this.pending.delete(msg.requestId);
      resolve(msg);
      return;
    }
    if (msg.type === 'error') {
      if (msg.loadSeq !== undefined && msg.loadSeq !== this.loadSeq) return;
      if (this._loadResolve) {
        this._loadResolve(false);
        this._loadResolve = null;
      }
      if (msg.requestId && this.pending.has(msg.requestId)) {
        const { resolve } = this.pending.get(msg.requestId);
        this.pending.delete(msg.requestId);
        resolve(null);
      }
    }
  }

  async parse(rawText, now = new Date()) {
    // Tier 1 runs synchronously in <0.02ms.
    const fast = parseCommand(rawText, now);
    if (
      fast.reason === 'empty_input' ||
      fast.reason === 'negated_command' ||
      (fast.intent !== 'unknown' && fast.nlu_tier === 'rule' && fast.confidence >= CONFIG.ruriMinFallbackConfidence)
    ) {
      return fast;
    }

    // Tier 2: use ruri-v3-30m-ONNX for abstract/paraphrased utterances when loaded.
    if (!this.isReady || !this.worker) {
      return fast;
    }

    const queryText = fast.normalized_text || rawText;
    const reply = await new Promise((resolve) => {
      const requestId = ++this.requestSeq;
      const timer = window.setTimeout(() => {
        this.pending.delete(requestId);
        resolve(null);
      }, 1500);
      this.pending.set(requestId, {
        resolve: (val) => {
          window.clearTimeout(timer);
          resolve(val);
        },
      });
      this.worker.postMessage({
        type: 'classify',
        requestId,
        text: queryText,
        minScore: CONFIG.ruriMinSimilarity,
        minMargin: CONFIG.ruriMinMargin,
      });
    });

    if (!reply || !reply.match) {
      return fast;
    }

    return buildCommandForResolvedIntent(
      reply.match,
      rawText,
      queryText,
      now,
      'ruri-v3-30m'
    );
  }

  dispose() {
    this.loadSeq += 1;
    if (this.worker) {
      this.worker.terminate();
      this.worker = null;
    }
    this.isReady = false;
    if (this._loadResolve) {
      this._loadResolve(false);
      this._loadResolve = null;
    }
    for (const [, entry] of this.pending) {
      entry.resolve(null);
    }
    this.pending.clear();
  }
}
