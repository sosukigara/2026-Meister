import { CONFIG } from './config.js';
import { buildGrammarJson } from './grammar.js';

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

export class OfflineSttEngine {
  constructor({ onStatus, onPartial, onFinal, onLevel, onError }) {
    this.onStatus = onStatus;
    this.onPartial = onPartial;
    this.onFinal = onFinal;
    this.onLevel = onLevel || (() => {});
    this.onError = onError;

    this.model = null;
    this.recognizer = null;
    this.audioContext = null;
    this.workletLoaded = false;
    this.mediaStream = null;
    this.sourceNode = null;
    this.captureNode = null;
    this.zeroGainNode = null;

    this.useGrammar = CONFIG.useGrammarByDefault;
    this.micGain = CONFIG.defaultMicGain;
    this.isReady = false;
    this.isListening = false;
    this.sessionSeq = 0;
    this.finalParts = [];
    this.lastPartial = '';
    this.stopTimerId = null;
  }

  setGrammarEnabled(enabled) {
    this.useGrammar = Boolean(enabled);
  }

  setMicGain(gain) {
    this.micGain = Math.min(CONFIG.maxMicGain, Math.max(CONFIG.minMicGain, Number(gain) || CONFIG.defaultMicGain));
    if (this.captureNode && this.captureNode.port) {
      this.captureNode.port.postMessage({ type: 'gain', value: this.micGain });
    }
  }

  async init() {
    if (typeof window.Vosk === 'undefined') {
      throw new Error(
        'ローカルの assets/vosk.js が読み込まれていません。tools/voice_cmd_proto/fetch_assets.sh を実行してください。'
      );
    }

    // Blob Workers in Chrome cannot resolve relative fetch URLs; resolve against location.href first.
    const resolvedModelUrl = new URL(CONFIG.modelUrl, window.location.href).href;

    this.onStatus('loading', 'モデルファイルを確認中...');
    const headResp = await fetch(resolvedModelUrl, { method: 'HEAD' }).catch(() => null);
    if (!headResp || !headResp.ok) {
      throw new Error(
        `モデルファイルが見つかりません (${CONFIG.modelUrl})。fetch_assets.sh を実行して配置してください。`
      );
    }

    this.onStatus('loading', '日本語音声モデルをブラウザ内で展開中...（初回は数秒かかります）');
    this.model = await this._loadModel(resolvedModelUrl);
    this.isReady = true;
    this.onStatus('ready', '準備完了（完全オフライン）');
  }

  _loadModel(resolvedModelUrl) {
    return new Promise((resolve, reject) => {
      let settled = false;
      const model = new window.Vosk.Model(resolvedModelUrl, CONFIG.voskLogLevel);

      model.on('load', (message) => {
        if (settled) return;
        settled = true;
        if (message && message.result) {
          resolve(model);
        } else {
          reject(new Error('Voskモデルの初期化に失敗しました（.tar.gz 形式を確認してください）。'));
        }
      });

      model.on('error', (message) => {
        if (settled) return;
        settled = true;
        reject(new Error(`Voskモデル読込エラー: ${message?.error || 'unknown error'}`));
      });
    });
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

  async startListening() {
    if (!this.isReady || !this.model) {
      throw new Error('モデルがまだ準備完了していません。');
    }
    if (this.isListening) return;

    this._cleanupRecognizer();
    this.isListening = true;
    const currentSeq = ++this.sessionSeq;

    try {
      await this._ensureAudioPipeline();
    } catch (err) {
      this.isListening = false;
      throw err;
    }

    if (!this.isListening || this.sessionSeq !== currentSeq) {
      this.onStatus('ready', '準備完了（完全オフライン）');
      return;
    }

    this.finalParts = [];
    this.lastPartial = '';

    // Always feed 16kHz PCM to KaldiRecognizer after worklet/fallback resampling.
    const grammarJson = this.useGrammar ? buildGrammarJson() : undefined;
    const recognizer = new this.model.KaldiRecognizer(CONFIG.targetSampleRate, grammarJson);
    this.recognizer = recognizer;

    recognizer.on('partialresult', (message) => {
      if (this.recognizer !== recognizer) return;
      const partial = message?.result?.partial || '';
      this.lastPartial = partial;
      const combined = [...this.finalParts, partial].filter(Boolean).join(' ');
      this.onPartial(combined);
    });

    recognizer.on('result', (message) => {
      if (this.recognizer !== recognizer) return;
      const text = (message?.result?.text || '').trim();
      if (text) {
        this.finalParts.push(text);
        this.lastPartial = '';
      }
      if (!this.isListening) {
        this._finishUtterance(recognizer);
      } else {
        this.onPartial(this.finalParts.join(' '));
      }
    });

    recognizer.on('error', (message) => {
      if (this.recognizer !== recognizer) return;
      this.onError(new Error(`認識エラー: ${message?.error || 'unknown error'}`));
    });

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
        if (!this.isListening || this.recognizer !== recognizer) return;
        const msg = event.data;
        if (!msg || msg.type !== 'chunk') return;
        this.onLevel(msg.rms);
        try {
          recognizer.acceptWaveformFloat(msg.samples, CONFIG.targetSampleRate);
        } catch (err) {
          this.onError(err);
        }
      };
      this.captureNode = workletNode;
    } else {
      const procNode = this.audioContext.createScriptProcessor(CONFIG.fallbackBufferSize, 1, 1);
      procNode.onaudioprocess = (event) => {
        if (!this.isListening || this.recognizer !== recognizer) return;
        const input = event.inputBuffer.getChannelData(0);
        const { samples, rms } = resampleToTarget(
          input,
          event.inputBuffer.sampleRate,
          CONFIG.targetSampleRate,
          this.micGain
        );
        this.onLevel(rms);
        try {
          recognizer.acceptWaveformFloat(samples, CONFIG.targetSampleRate);
        } catch (err) {
          this.onError(err);
        }
      };
      this.captureNode = procNode;
    }

    this.sourceNode.connect(this.captureNode);
    this.captureNode.connect(this.zeroGainNode);
    this.zeroGainNode.connect(this.audioContext.destination);

    const modeLabel = this.useGrammar ? '語彙制約' : '自由発話';
    const audioLabel = this.workletLoaded ? 'Worklet' : 'Fallback';
    this.onStatus('listening', `録音中... (${modeLabel} / ${audioLabel} 16kHz)`);
  }

  stopListening() {
    if (!this.isListening) return;
    this.isListening = false;
    this.sessionSeq += 1;
    this.onLevel(0);
    this._disconnectAudioNodes();

    const recognizer = this.recognizer;
    if (!recognizer) {
      this.onStatus('ready', '準備完了（完全オフライン）');
      return;
    }

    this.onStatus('processing', '発話を確定中...');
    try {
      recognizer.retrieveFinalResult();
    } catch (err) {
      this.onError(err);
      this._finishUtterance(recognizer);
      return;
    }

    this.stopTimerId = window.setTimeout(() => {
      if (this.recognizer === recognizer) {
        this._finishUtterance(recognizer);
      }
    }, CONFIG.finalResultTimeoutMs);
  }

  _finishUtterance(recognizer) {
    if (this.stopTimerId !== null) {
      window.clearTimeout(this.stopTimerId);
      this.stopTimerId = null;
    }
    const confirmed = (
      this.finalParts.length > 0 ? this.finalParts.join(' ') : this.lastPartial
    ).trim();

    if (this.recognizer === recognizer) {
      this._cleanupRecognizer();
    }
    this.onStatus('ready', '準備完了（完全オフライン）');
    this.onFinal(confirmed);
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

  _cleanupRecognizer() {
    if (this.stopTimerId !== null) {
      window.clearTimeout(this.stopTimerId);
      this.stopTimerId = null;
    }
    if (this.recognizer) {
      try {
        this.recognizer.remove();
      } catch (_) {
        // Ignore teardown errors if worker was already terminated.
      }
      this.recognizer = null;
    }
  }

  dispose() {
    this.isListening = false;
    this.sessionSeq += 1;
    this.onLevel(0);
    this._disconnectAudioNodes();
    this._cleanupRecognizer();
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
    if (this.model) {
      try {
        this.model.terminate();
      } catch (_) {
        // Ignore worker shutdown errors on unload.
      }
      this.model = null;
    }
    this.isReady = false;
  }
}
