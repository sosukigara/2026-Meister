import { CONFIG } from './config.js';

function resampleToTarget(input, srcRate, dstRate, gain) {
  if (Math.abs(srcRate - dstRate) < 1) {
    const out = new Float32Array(input.length);
    let sumSq = 0;
    for (let i = 0; i < input.length; i += 1) {
      const s = Math.tanh(input[i] * gain);
      out[i] = s;
      sumSq += s * s;
    }
    return { samples: out, rms: Math.sqrt(sumSq / Math.max(1, out.length)) };
  }
  const ratio = srcRate / dstRate;
  const outLen = Math.max(1, Math.floor(input.length / ratio));
  const out = new Float32Array(outLen);
  let sumSq = 0;
  for (let i = 0; i < outLen; i += 1) {
    const pos = i * ratio;
    const idx = Math.floor(pos);
    const frac = pos - idx;
    const s0 = input[idx];
    const s1 = idx + 1 < input.length ? input[idx + 1] : s0;
    const s = Math.tanh((s0 + (s1 - s0) * frac) * gain);
    out[i] = s;
    sumSq += s * s;
  }
  return { samples: out, rms: Math.sqrt(sumSq / outLen) };
}

function concatChunks(chunks, totalSamples) {
  const merged = new Float32Array(totalSamples);
  let offset = 0;
  for (const chunk of chunks) {
    merged.set(chunk, offset);
    offset += chunk.length;
  }
  return merged;
}

function computeRms(samples) {
  let sumSq = 0;
  for (let i = 0; i < samples.length; i += 1) {
    sumSq += samples[i] * samples[i];
  }
  return Math.sqrt(sumSq / Math.max(1, samples.length));
}

export class OfflineSttEngine {
  constructor({ onStatus, onPartial, onFinal, onLevel, onError }) {
    this.onStatus = onStatus;
    this.onPartial = onPartial;
    this.onFinal = onFinal;
    this.onLevel = onLevel || (() => {});
    this.onError = onError;

    this.worker = null;
    this.audioContext = null;
    this.workletLoaded = false;
    this.mediaStream = null;
    this.sourceNode = null;
    this.captureNode = null;
    this.zeroGainNode = null;

    this.modelId = CONFIG.defaultModelId;
    this.threadedWasm = false;
    this.micGain = CONFIG.defaultMicGain;
    this.isReady = false;
    this.isListening = false;
    this.sessionSeq = 0;

    this.chunks = [];
    this.totalSamples = 0;
    this.workerBusy = false;
    this.pendingFinalAudio = null;
    this.partialTimerId = null;
    this.lastPartialSampleCount = 0;
    this.requestSeq = 0;
    this.pendingFinalSamples = 0;
    this.loadMs = 0;
    this.wasmThreads = 1;
    this.audioChunks = 0;
    this.rmsSum = 0;
    this.rmsTotalSamples = 0;
    this.clippedChunks = 0;
    this.partialCount = 0;
    this.firstPartialMs = 0;
    this.recordStartedAt = 0;
    this.activeFinalRequestId = null;
  }

  setMicGain(gain) {
    this.micGain = Math.min(
      CONFIG.maxMicGain,
      Math.max(CONFIG.minMicGain, Number(gain) || CONFIG.defaultMicGain)
    );
    if (this.captureNode && this.captureNode.port) {
      this.captureNode.port.postMessage({ type: 'gain', value: this.micGain });
    }
  }

  async init(modelId = this.modelId) {
    this.modelId = modelId;
    this.isReady = false;
    this.onStatus('loading', `ローカルアセット確認中 (${modelId})...`);

    const libUrl = new URL('./assets/transformers.min.js', window.location.href).href;
    const modelCfgUrl = new URL(`./assets/models/${modelId}/config.json`, window.location.href).href;
    const [libResp, cfgResp] = await Promise.all([
      fetch(libUrl, { method: 'HEAD' }).catch(() => null),
      fetch(modelCfgUrl, { method: 'HEAD' }).catch(() => null),
    ]);
    if (!libResp || !libResp.ok) {
      throw new Error(
        'ローカルの assets/transformers.min.js が見つかりません。./tools/voice_cmd_proto/fetch_assets.sh を実行してください。'
      );
    }
    if (!cfgResp || !cfgResp.ok) {
      const flag = modelId === 'whisper-tiny' ? ' --tiny' : '';
      throw new Error(
        `ローカルモデル (${modelId}) が見つかりません。./tools/voice_cmd_proto/fetch_assets.sh${flag} を実行してください。`
      );
    }

    if (!this.worker) {
      const workerUrl = new URL(CONFIG.workerUrl, window.location.href).href;
      this.worker = new Worker(workerUrl, { type: 'module' });
      this.worker.onmessage = (event) => this._handleWorkerMessage(event.data);
      this.worker.onerror = (err) => {
        this.onError(new Error(`Whisper Workerエラー: ${err.message || 'unknown error'}`));
      };
    }

    await new Promise((resolve, reject) => {
      this._loadResolve = resolve;
      this._loadReject = reject;
      this.worker.postMessage({ type: 'load', modelId });
    });
  }

  _handleWorkerMessage(msg) {
    if (!msg) return;
    if (msg.type === 'progress') {
      this.onStatus('loading', msg.message);
      return;
    }
    if (msg.type === 'ready') {
      this.isReady = true;
      this.threadedWasm = Boolean(msg.threaded);
      this.loadMs = Number(msg.loadMs) || 0;
      this.wasmThreads = Number(msg.threads) || 1;
      const modeText = this.threadedWasm ? 'マルチスレッドWASM' : 'シングルスレッドWASM';
      this.onStatus('ready', `準備完了（${msg.modelId} / ${modeText}・完全オフライン）`);
      if (this._loadResolve) {
        this._loadResolve();
        this._loadResolve = null;
        this._loadReject = null;
      }
      return;
    }
    if (msg.type === 'partial') {
      this.workerBusy = false;
      if (this.isListening && msg.text) {
        this.partialCount += 1;
        if (!this.firstPartialMs) {
          this.firstPartialMs = Math.round(performance.now() - this.recordStartedAt);
        }
        this.onPartial(msg.text, msg.elapsedMs);
      }
      this._flushPendingFinal();
      return;
    }
    if (msg.type === 'final') {
      this.workerBusy = false;
      if (msg.requestId === this.activeFinalRequestId) {
        this.activeFinalRequestId = null;
        const modeText = this.threadedWasm ? 'マルチスレッドWASM' : 'シングルスレッドWASM';
        this.onStatus('ready', `準備完了（${this.modelId} / ${modeText}・推論 ${msg.elapsedMs}ms）`);
        const sampleCount = this.pendingFinalSamples;
        this.pendingFinalSamples = 0;
        this.onFinal(msg.text, msg.elapsedMs, sampleCount);
      }
      return;
    }
    if (msg.type === 'error') {
      this.workerBusy = false;
      const err = new Error(msg.message || 'Whisper推論エラー');
      if (this._loadReject) {
        this._loadReject(err);
        this._loadResolve = null;
        this._loadReject = null;
      } else {
        this.onError(err);
      }
    }
  }

  async _ensureAudioPipeline() {
    if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
      throw new Error(
        'マイクAPIが利用できません。http://localhost:8000 等で開いているか確認してください。'
      );
    }

    if (!this.audioContext) {
      const AudioCtx = window.AudioContext || window.webkitAudioContext;
      this.audioContext = new AudioCtx({ sampleRate: CONFIG.targetSampleRate });
    }
    if (this.audioContext.state === 'suspended') {
      await this.audioContext.resume();
    }

    if (!this.workletLoaded && this.audioContext.audioWorklet) {
      try {
        const workletUrl = new URL(CONFIG.workletUrl, window.location.href).href;
        await this.audioContext.audioWorklet.addModule(workletUrl);
        this.workletLoaded = true;
      } catch (_) {
        this.workletLoaded = false;
      }
    }

    if (!this.mediaStream) {
      this.mediaStream = await navigator.mediaDevices.getUserMedia({
        video: false,
        audio: {
          echoCancellation: true,
          noiseSuppression: true,
          autoGainControl: true,
          channelCount: 1,
        },
      });
    }
  }

  _appendAudioChunk(samples, rms) {
    const maxSamples = CONFIG.targetSampleRate * CONFIG.maxRecordingSeconds;
    if (this.totalSamples < maxSamples) {
      this.chunks.push(samples);
      this.totalSamples += samples.length;
      this.audioChunks += 1;
      this.rmsSum += rms * samples.length;
      this.rmsTotalSamples += samples.length;
      if (rms >= 0.95) this.clippedChunks += 1;
    }
    this.onLevel(rms);
  }

  _schedulePartialDecode() {
    this._clearPartialTimer();
    this.partialTimerId = window.setInterval(() => {
      if (!this.isListening || this.workerBusy) return;
      const minSamples = CONFIG.targetSampleRate * CONFIG.minPartialSeconds;
      if (this.totalSamples < minSamples || this.totalSamples === this.lastPartialSampleCount) {
        return;
      }
      const snapshot = concatChunks(this.chunks, this.totalSamples);
      if (computeRms(snapshot) < CONFIG.minSpeechRms) return;

      this.lastPartialSampleCount = this.totalSamples;
      this.workerBusy = true;
      const requestId = ++this.requestSeq;
      this.worker.postMessage(
        { type: 'transcribe', audio: snapshot, requestId, isPartial: true },
        [snapshot.buffer]
      );
    }, CONFIG.partialIntervalMs);
  }

  _clearPartialTimer() {
    if (this.partialTimerId !== null) {
      window.clearInterval(this.partialTimerId);
      this.partialTimerId = null;
    }
  }

  async startListening() {
    if (!this.isReady || !this.worker) {
      throw new Error('Whisperモデルがまだ準備完了していません。');
    }
    if (this.isListening) return;

    this.isListening = true;
    const currentSeq = ++this.sessionSeq;

    try {
      await this._ensureAudioPipeline();
    } catch (err) {
      this.isListening = false;
      throw err;
    }

    if (!this.isListening || this.sessionSeq !== currentSeq) {
      this.onStatus('ready', `準備完了（${this.modelId}・完全オフライン）`);
      return;
    }

    this.chunks = [];
    this.totalSamples = 0;
    this.lastPartialSampleCount = 0;
    this.pendingFinalAudio = null;
    this.audioChunks = 0;
    this.rmsSum = 0;
    this.rmsTotalSamples = 0;
    this.clippedChunks = 0;
    this.partialCount = 0;
    this.firstPartialMs = 0;
    this.recordStartedAt = performance.now();

    this.sourceNode = this.audioContext.createMediaStreamSource(this.mediaStream);
    this.zeroGainNode = this.audioContext.createGain();
    this.zeroGainNode.gain.value = 0;

    if (this.workletLoaded) {
      const workletNode = new AudioWorkletNode(this.audioContext, 'pcm-capture', {
        numberOfInputs: 1,
        numberOfOutputs: 1,
        channelCount: 1,
        processorOptions: {
          targetSampleRate: CONFIG.targetSampleRate,
          chunkSamples: CONFIG.workletChunkSamples16k,
          gain: this.micGain,
        },
      });
      workletNode.port.onmessage = (event) => {
        if (!this.isListening) return;
        const msg = event.data;
        if (!msg || msg.type !== 'chunk') return;
        this._appendAudioChunk(msg.samples, msg.rms);
      };
      this.captureNode = workletNode;
    } else {
      const procNode = this.audioContext.createScriptProcessor(CONFIG.fallbackBufferSize, 1, 1);
      procNode.onaudioprocess = (event) => {
        if (!this.isListening) return;
        const input = event.inputBuffer.getChannelData(0);
        const { samples, rms } = resampleToTarget(
          input,
          event.inputBuffer.sampleRate,
          CONFIG.targetSampleRate,
          this.micGain
        );
        this._appendAudioChunk(samples, rms);
      };
      this.captureNode = procNode;
    }

    this.sourceNode.connect(this.captureNode);
    this.captureNode.connect(this.zeroGainNode);
    this.zeroGainNode.connect(this.audioContext.destination);

    this._schedulePartialDecode();
    const audioLabel = this.workletLoaded ? 'Worklet' : 'Fallback';
    this.onStatus('listening', `録音中... (${this.modelId} / ${audioLabel} 16kHz)`);
  }

  stopListening() {
    if (!this.isListening) return;
    this.isListening = false;
    this.sessionSeq += 1;
    this._clearPartialTimer();
    this.onLevel(0);
    this._disconnectAudioNodes();

    const minFinal = CONFIG.targetSampleRate * CONFIG.minFinalSeconds;
    if (this.totalSamples < minFinal) {
      this.onStatus('ready', `準備完了（${this.modelId}・完全オフライン）`);
      this.pendingFinalSamples = 0;
      this.onFinal('', 0, this.totalSamples);
      return;
    }

    this.pendingFinalSamples = this.totalSamples;
    const fullAudio = concatChunks(this.chunks, this.totalSamples);
    this.chunks = [];
    this.totalSamples = 0;

    if (computeRms(fullAudio) < CONFIG.minSpeechRms) {
      this.onStatus('ready', `準備完了（${this.modelId}・完全オフライン）`);
      const sampleCount = this.pendingFinalSamples;
      this.pendingFinalSamples = 0;
      this.onFinal('', 0, sampleCount);
      return;
    }

    this.onStatus('processing', 'Whisper で文字起こし確定中...');
    this.pendingFinalAudio = fullAudio;
    this._flushPendingFinal();
  }

  _flushPendingFinal() {
    if (!this.pendingFinalAudio || this.workerBusy || !this.worker) return;
    const audio = this.pendingFinalAudio;
    this.pendingFinalAudio = null;
    this.workerBusy = true;
    const requestId = ++this.requestSeq;
    this.activeFinalRequestId = requestId;
    this.worker.postMessage(
      { type: 'transcribe', audio, requestId, isPartial: false },
      [audio.buffer]
    );
  }

  _disconnectAudioNodes() {
    if (this.captureNode) {
      if (this.captureNode.port) {
        this.captureNode.port.postMessage({ type: 'stop' });
        this.captureNode.port.onmessage = null;
      } else {
        this.captureNode.onaudioprocess = null;
      }
      this.captureNode.disconnect();
      this.captureNode = null;
    }
    if (this.sourceNode) {
      this.sourceNode.disconnect();
      this.sourceNode = null;
    }
    if (this.zeroGainNode) {
      this.zeroGainNode.disconnect();
      this.zeroGainNode = null;
    }
  }

  dispose() {
    this.isListening = false;
    this.sessionSeq += 1;
    this._clearPartialTimer();
    this.onLevel(0);
    this._disconnectAudioNodes();
    if (this.mediaStream) {
      for (const track of this.mediaStream.getTracks()) {
        track.stop();
      }
      this.mediaStream = null;
    }
    if (this.audioContext) {
      this.audioContext.close().catch(() => {});
      this.audioContext = null;
      this.workletLoaded = false;
    }
    if (this.worker) {
      this.worker.terminate();
      this.worker = null;
    }
    this.isReady = false;
  }
}
