import { CONFIG } from './config.js';
import { preprocessAudioForAsr } from './audio_preprocess.js';

function fastTanh(x) {
  if (x >= 3) return 1;
  if (x <= -3) return -1;
  const x2 = x * x;
  return (x * (27 + x2)) / (27 + 9 * x2);
}

function resampleToTarget(input, srcRate, dstRate, gain) {
  if (!input || input.length === 0 || srcRate <= 0 || dstRate <= 0) {
    return { samples: new Float32Array(0), rms: 0 };
  }
  if (Math.abs(srcRate - dstRate) < 1) {
    const out = new Float32Array(input.length);
    let sumSq = 0;
    for (let i = 0; i < input.length; i += 1) {
      const s = fastTanh(input[i] * gain);
      out[i] = s;
      sumSq += s * s;
    }
    return { samples: out, rms: Math.sqrt(sumSq / Math.max(1, out.length)) };
  }
  const ratio = srcRate / dstRate;
  const outLen = Math.max(1, Math.floor(input.length / ratio));
  const out = new Float32Array(outLen);
  let sumSq = 0;
  const lastIdx = input.length - 1;
  for (let i = 0; i < outLen; i += 1) {
    const pos = i * ratio;
    const idx = pos | 0;
    const frac = pos - idx;
    const s0 = input[idx];
    const s1 = idx < lastIdx ? input[idx + 1] : s0;
    const s = fastTanh((s0 + (s1 - s0) * frac) * gain);
    out[i] = s;
    sumSq += s * s;
  }
  return { samples: out, rms: Math.sqrt(sumSq / outLen) };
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
    this.device = 'wasm';
    this.threadedWasm = false;
    this.promptBiased = false;
    this.micGain = CONFIG.defaultMicGain;
    this.isReady = false;
    this.isListening = false;
    this.sessionSeq = 0;
    this.initSeq = 0;

    // Pre-allocated contiguous PCM capture buffer (eliminates per-partial concatChunks copies).
    this.maxSamples = CONFIG.targetSampleRate * CONFIG.maxRecordingSeconds;
    this.captureBuffer = new Float32Array(this.maxSamples);
    this.totalSamples = 0;
    this.workerBusy = false;
    this.pendingFinalAudio = null;
    this.partialTimerId = null;
    this._flushTimerId = null;
    this.lastPartialSampleCount = 0;
    this.lastPartialElapsedMs = 0;
    this.speechSinceLastPartial = false;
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
    this.lastVadTrimmedRatio = 0;
  }

  _backendLabel() {
    if (this.device === 'webgpu') return 'WebGPU';
    return this.threadedWasm ? 'マルチスレッドWASM' : 'シングルスレッドWASM';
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
    const myInitSeq = ++this.initSeq;
    if (this._loadReject) {
      const prevReject = this._loadReject;
      this._loadResolve = null;
      this._loadReject = null;
      prevReject(new Error('モデルの再読込によりキャンセルされました。'));
    }
    this.modelId = modelId;
    this.isReady = false;
    this.onStatus('loading', `ローカルアセット確認中 (${modelId})...`);

    const libUrl = new URL('./assets/transformers.min.js', window.location.href).href;
    const modelCfgUrl = new URL(`./assets/models/${modelId}/config.json`, window.location.href).href;
    const [libResp, cfgResp] = await Promise.all([
      fetch(libUrl, { method: 'HEAD' }).catch(() => null),
      fetch(modelCfgUrl, { method: 'HEAD' }).catch(() => null),
    ]);
    if (myInitSeq !== this.initSeq) return;
    if (!libResp || !libResp.ok) {
      throw new Error(
        'ローカルの assets/transformers.min.js が見つかりません。./tools/voice_cmd_proto/fetch_assets.sh を実行してください。'
      );
    }
    if (!cfgResp || !cfgResp.ok) {
      const flagMap = {
        'whisper-tiny': ' --tiny',
        'whisper-small': ' --small',
        'kotoba-whisper-v2.2-ONNX': ' --kotoba',
      };
      const flag = flagMap[modelId] || '';
      throw new Error(
        `ローカルモデル (${modelId}) が見つかりません。./tools/voice_cmd_proto/fetch_assets.sh${flag} を実行してください。`
      );
    }

    if (!this.worker) {
      const workerUrl = new URL(CONFIG.workerUrl, window.location.href).href;
      this.worker = new Worker(workerUrl, { type: 'module' });
      this.worker.onmessage = (event) => this._handleWorkerMessage(event.data);
      this.worker.onerror = (err) => {
        const error = new Error(`Whisper Workerエラー: ${err.message || 'unknown error'}`);
        this.workerBusy = false;
        if (this._loadReject) {
          this._loadReject(error);
          this._loadResolve = null;
          this._loadReject = null;
        } else {
          this.onError(error);
        }
      };
    }

    await new Promise((resolve, reject) => {
      if (this._loadReject) {
        this._loadReject(new Error('モデルの再読込によりキャンセルされました。'));
      }
      this._loadResolve = resolve;
      this._loadReject = reject;
      this.worker.postMessage({
        type: 'load',
        loadSeq: myInitSeq,
        modelId,
        initialPrompt: CONFIG.whisperInitialPrompt,
        preferWebGpu: CONFIG.preferWebGpu,
      });
    });
  }

  _handleWorkerMessage(msg) {
    if (!msg) return;
    if (msg.type === 'progress') {
      this.onStatus('loading', msg.message);
      return;
    }
    if (msg.type === 'ready') {
      if (msg.loadSeq !== undefined && msg.loadSeq !== this.initSeq) return;
      if (msg.modelId && msg.modelId !== this.modelId) return;
      this.isReady = true;
      this.device = msg.device || 'wasm';
      this.threadedWasm = Boolean(msg.threaded);
      this.promptBiased = Boolean(msg.promptBiased);
      this.loadMs = Number(msg.loadMs) || 0;
      this.wasmThreads = Number(msg.threads) || 1;
      this.onStatus('ready', `準備完了（${msg.modelId} / ${this._backendLabel()}・完全オフライン）`);
      if (this._loadResolve) {
        this._loadResolve();
        this._loadResolve = null;
        this._loadReject = null;
      }
      return;
    }
    if (msg.type === 'partial') {
      this.workerBusy = false;
      this.lastPartialElapsedMs = Number(msg.elapsedMs) || 0;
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
        const trimPct = Math.round(this.lastVadTrimmedRatio * 100);
        const trimNote = trimPct > 5 ? `・無音${trimPct}%削減` : '';
        this.onStatus('ready', `準備完了（${this.modelId} / ${this._backendLabel()}・推論 ${msg.elapsedMs}ms${trimNote}）`);
        const sampleCount = this.pendingFinalSamples;
        this.pendingFinalSamples = 0;
        this.onFinal(msg.text, msg.elapsedMs, sampleCount);
      }
      return;
    }
    if (msg.type === 'error') {
      if (msg.loadSeq !== undefined) {
        if (msg.loadSeq !== this.initSeq) return;
        const err = new Error(msg.message || 'Whisperモデル読込エラー');
        if (this._loadReject) {
          this._loadReject(err);
          this._loadResolve = null;
          this._loadReject = null;
        } else {
          this.onError(err);
        }
        return;
      }
      this.workerBusy = false;
      const err = new Error(msg.message || 'Whisper推論エラー');
      if (this._loadReject) {
        this._loadReject(err);
        this._loadResolve = null;
        this._loadReject = null;
      } else if (this.pendingFinalAudio) {
        // Partial decode failed while final audio is waiting; proceed with final decode.
        this._flushPendingFinal();
      } else {
        if (msg.requestId === this.activeFinalRequestId) {
          this.activeFinalRequestId = null;
          this.pendingFinalSamples = 0;
        }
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
    const remaining = this.maxSamples - this.totalSamples;
    if (remaining > 0) {
      const copyLen = samples.length <= remaining ? samples.length : remaining;
      this.captureBuffer.set(
        copyLen === samples.length ? samples : samples.subarray(0, copyLen),
        this.totalSamples
      );
      this.totalSamples += copyLen;
      this.audioChunks += 1;
      this.rmsSum += rms * copyLen;
      this.rmsTotalSamples += copyLen;
      if (rms >= CONFIG.minSpeechRms) this.speechSinceLastPartial = true;
      if (rms >= 0.95) this.clippedChunks += 1;
    }
    if (this.isListening) {
      this.onLevel(rms);
    }
  }

  _schedulePartialDecode() {
    this._clearPartialTimer();
    const minSamples = CONFIG.targetSampleRate * CONFIG.minPartialSeconds;
    const windowSamples = CONFIG.targetSampleRate * (CONFIG.partialWindowSeconds || 6);
    const minDeltaSlow = CONFIG.targetSampleRate * 0.5;

    this.partialTimerId = window.setInterval(() => {
      if (!this.isListening || this.workerBusy || !this.speechSinceLastPartial) return;
      if (this.totalSamples < minSamples || this.totalSamples === this.lastPartialSampleCount) {
        return;
      }
      // Adaptive throttle: if the last partial decode was slow, wait for >=0.5s of new audio.
      if (this.lastPartialElapsedMs > 600 && (this.totalSamples - this.lastPartialSampleCount) < minDeltaSlow) {
        return;
      }

      const startIdx = this.totalSamples > windowSamples ? this.totalSamples - windowSamples : 0;
      const view = this.captureBuffer.subarray(startIdx, this.totalSamples);
      const prepared = preprocessAudioForAsr(view, {
        sampleRate: CONFIG.targetSampleRate,
        minSpeechRms: CONFIG.minSpeechRms,
        highPassHz: CONFIG.vadHighPassHz,
        prePadMs: CONFIG.vadPrePadMs,
        postPadMs: CONFIG.vadPostPadMs,
      });
      if (!prepared.hasSpeech) {
        this.speechSinceLastPartial = false;
        return;
      }

      this.lastPartialSampleCount = this.totalSamples;
      this.speechSinceLastPartial = false;
      this.workerBusy = true;
      const requestId = ++this.requestSeq;
      this.worker.postMessage(
        {
          type: 'transcribe',
          audio: prepared.samples,
          requestId,
          isPartial: true,
          maxNewTokens: CONFIG.whisperMaxNewTokensPartial,
        },
        [prepared.samples.buffer]
      );
    }, CONFIG.partialIntervalMs);
  }

  _clearPartialTimer() {
    if (this.partialTimerId !== null) {
      window.clearInterval(this.partialTimerId);
      this.partialTimerId = null;
    }
  }

  _clearFlushTimer() {
    if (this._flushTimerId !== null) {
      window.clearTimeout(this._flushTimerId);
      this._flushTimerId = null;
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
      this.onStatus('ready', `準備完了（${this.modelId} / ${this._backendLabel()}・完全オフライン）`);
      return;
    }

    this.totalSamples = 0;
    this.lastPartialSampleCount = 0;
    this.lastPartialElapsedMs = 0;
    this.speechSinceLastPartial = false;
    this.pendingFinalAudio = null;
    this.audioChunks = 0;
    this.rmsSum = 0;
    this.rmsTotalSamples = 0;
    this.clippedChunks = 0;
    this.partialCount = 0;
    this.firstPartialMs = 0;
    this.lastVadTrimmedRatio = 0;
    this.recordStartedAt = performance.now();

    this._disconnectAudioNodes();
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
    const stopSeq = ++this.sessionSeq;
    this._clearPartialTimer();
    this.onLevel(0);

    const finalize = () => {
      if (this.sessionSeq !== stopSeq) return;
      this._disconnectAudioNodes();
      this._finalizeStoppedRecording();
    };

    // Wait briefly for AudioWorklet _flushPartial() tail chunk before disconnecting.
    if (this.captureNode && this.captureNode.port) {
      let done = false;
      const finishOnce = () => {
        if (done) return;
        done = true;
        this._clearFlushTimer();
        finalize();
      };
      this._clearFlushTimer();
      this._flushTimerId = window.setTimeout(finishOnce, 60);
      this.captureNode.port.onmessage = (event) => {
        const msg = event.data;
        if (msg && msg.type === 'chunk') {
          if (msg.samples && msg.samples.length > 0) {
            this._appendAudioChunk(msg.samples, msg.rms);
          }
          if (msg.flushed) {
            finishOnce();
          }
        }
      };
      this.captureNode.port.postMessage({ type: 'stop' });
      return;
    }

    finalize();
  }

  _finalizeStoppedRecording() {
    const minFinal = CONFIG.targetSampleRate * CONFIG.minFinalSeconds;
    const rawSamples = this.totalSamples;
    this.totalSamples = 0;

    if (rawSamples < minFinal) {
      this.onStatus('ready', `準備完了（${this.modelId} / ${this._backendLabel()}・完全オフライン）`);
      this.pendingFinalSamples = 0;
      this.onFinal('', 0, rawSamples);
      return;
    }

    const fullView = this.captureBuffer.subarray(0, rawSamples);
    const prepared = preprocessAudioForAsr(fullView, {
      sampleRate: CONFIG.targetSampleRate,
      minSpeechRms: CONFIG.minSpeechRms,
      highPassHz: CONFIG.vadHighPassHz,
      prePadMs: CONFIG.vadPrePadMs,
      postPadMs: CONFIG.vadPostPadMs,
    });

    if (!prepared.hasSpeech) {
      this.onStatus('ready', `準備完了（${this.modelId} / ${this._backendLabel()}・完全オフライン）`);
      this.pendingFinalSamples = 0;
      this.onFinal('', 0, rawSamples);
      return;
    }

    this.lastVadTrimmedRatio = prepared.trimmedRatio;
    this.pendingFinalSamples = prepared.samples.length;
    this.onStatus('processing', 'Whisper で文字起こし確定中...');
    this.pendingFinalAudio = prepared.samples;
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
      {
        type: 'transcribe',
        audio,
        requestId,
        isPartial: false,
        maxNewTokens: CONFIG.whisperMaxNewTokensFinal,
      },
      [audio.buffer]
    );
  }

  _disconnectAudioNodes() {
    this._clearFlushTimer();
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
    this.initSeq += 1;
    this._clearPartialTimer();
    this._clearFlushTimer();
    this.onLevel(0);
    this._disconnectAudioNodes();
    if (this._loadReject) {
      const reject = this._loadReject;
      this._loadResolve = null;
      this._loadReject = null;
      reject(new Error('STTエンジンが破棄されました。'));
    } else {
      this._loadResolve = null;
    }
    this.workerBusy = false;
    this.pendingFinalAudio = null;
    this.pendingFinalSamples = 0;
    this.activeFinalRequestId = 0;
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
