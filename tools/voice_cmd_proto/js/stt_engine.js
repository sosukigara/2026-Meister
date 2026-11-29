import { CONFIG } from './config.js';

export class OfflineSttEngine {
  constructor({ onStatus, onPartial, onFinal, onError }) {
    this.onStatus = onStatus;
    this.onPartial = onPartial;
    this.onFinal = onFinal;
    this.onError = onError;

    this.model = null;
    this.recognizer = null;
    this.audioContext = null;
    this.mediaStream = null;
    this.sourceNode = null;
    this.processorNode = null;
    this.zeroGainNode = null;

    this.isReady = false;
    this.isListening = false;
    this.sessionSeq = 0;
    this.finalParts = [];
    this.lastPartial = '';
    this.stopTimerId = null;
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

    // Abort if stopListening() was called while awaiting mic permission or AudioContext resume.
    if (!this.isListening || this.sessionSeq !== currentSeq) {
      this.onStatus('ready', '準備完了（完全オフライン）');
      return;
    }

    this.finalParts = [];
    this.lastPartial = '';

    // Pass actual AudioContext sampleRate because OS/browser may override requested 16000Hz.
    const actualRate = this.audioContext.sampleRate;
    const recognizer = new this.model.KaldiRecognizer(actualRate);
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
    this.processorNode = this.audioContext.createScriptProcessor(CONFIG.audioBufferSize, 1, 1);
    // Chrome requires ScriptProcessorNode to connect to destination to fire onaudioprocess;
    // zero-gain prevents mic loopback audio.
    this.zeroGainNode = this.audioContext.createGain();
    this.zeroGainNode.gain.value = 0;

    this.processorNode.onaudioprocess = (event) => {
      if (!this.isListening || this.recognizer !== recognizer) return;
      try {
        recognizer.acceptWaveform(event.inputBuffer);
      } catch (err) {
        this.onError(err);
      }
    };

    this.sourceNode.connect(this.processorNode);
    this.processorNode.connect(this.zeroGainNode);
    this.zeroGainNode.connect(this.audioContext.destination);
    this.onStatus('listening', `録音中... (${actualRate} Hz)`);
  }

  stopListening() {
    if (!this.isListening) return;
    this.isListening = false;
    this.sessionSeq += 1;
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

    // Fallback in case the worker emits no trailing result event after silence.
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
    if (this.processorNode) {
      this.processorNode.onaudioprocess = null;
      this.processorNode.disconnect();
      this.processorNode = null;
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
