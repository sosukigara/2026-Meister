// AudioWorkletProcessor: captures mono mic PCM off the main thread, applies fast soft-limited gain,
// downsamples to 16kHz, and posts fixed-size chunks + RMS meter levels.

// Fast rational Padé approximation of tanh(x) (max error < 0.004, avoids transcendental Math.tanh).
function fastTanh(x) {
  if (x >= 3) return 1;
  if (x <= -3) return -1;
  const x2 = x * x;
  return (x * (27 + x2)) / (27 + 9 * x2);
}

class PcmCaptureProcessor extends AudioWorkletProcessor {
  constructor(options) {
    super();
    const opts = (options && options.processorOptions) || {};
    this.targetRate =
      Number.isFinite(opts.targetSampleRate) && opts.targetSampleRate > 0
        ? opts.targetSampleRate
        : 16000;
    this.chunkSize =
      Number.isInteger(opts.chunkSamples) && opts.chunkSamples > 0
        ? opts.chunkSamples
        : 2048;
    this.gain =
      typeof opts.gain === 'number' && Number.isFinite(opts.gain) && opts.gain >= 0
        ? opts.gain
        : 1.5;
    this.active = true;

    this.outBuffer = new Float32Array(this.chunkSize);
    this.outIndex = 0;
    this.resampleCarry = 0;
    this.sumSq = 0;

    this.port.onmessage = (event) => {
      const msg = event.data;
      if (!msg) return;
      if (msg.type === 'gain' && typeof msg.value === 'number' && Number.isFinite(msg.value) && msg.value >= 0) {
        this.gain = msg.value;
      } else if (msg.type === 'stop') {
        this.active = false;
        this._flushPartial();
      }
    };
  }

  _flushPartial() {
    if (this.outIndex > 0) {
      const tail = this.outBuffer.slice(0, this.outIndex);
      this.outIndex = 0;
      this.sumSq = 0;
      this.port.postMessage({ type: 'chunk', samples: tail, rms: 0, flushed: true }, [tail.buffer]);
    } else {
      this.port.postMessage({ type: 'chunk', samples: new Float32Array(0), rms: 0, flushed: true });
    }
  }

  _emitFullChunk() {
    const rms = Math.sqrt(this.sumSq / this.chunkSize);
    const chunk = this.outBuffer;
    this.outBuffer = new Float32Array(this.chunkSize);
    this.outIndex = 0;
    this.sumSq = 0;
    this.port.postMessage({ type: 'chunk', samples: chunk, rms }, [chunk.buffer]);
  }

  process(inputs) {
    if (!this.active) return false;
    const input = inputs[0];
    if (!input || input.length === 0 || !input[0]) return true;

    const channel = input[0];
    const chLen = channel.length;
    const ratio = sampleRate / this.targetRate;
    const gain = this.gain;
    const chunkSize = this.chunkSize;

    if (Math.abs(ratio - 1) < 0.001) {
      for (let i = 0; i < chLen; i += 1) {
        const s = fastTanh(channel[i] * gain);
        this.outBuffer[this.outIndex++] = s;
        this.sumSq += s * s;
        if (this.outIndex >= chunkSize) this._emitFullChunk();
      }
    } else {
      let pos = this.resampleCarry;
      const lastIdx = chLen - 1;
      while (pos < chLen) {
        const idx = pos | 0;
        const frac = pos - idx;
        const s0 = channel[idx];
        const s1 = idx < lastIdx ? channel[idx + 1] : s0;
        const s = fastTanh((s0 + (s1 - s0) * frac) * gain);
        this.outBuffer[this.outIndex++] = s;
        this.sumSq += s * s;
        if (this.outIndex >= chunkSize) this._emitFullChunk();
        pos += ratio;
      }
      this.resampleCarry = pos - chLen;
    }

    return true;
  }
}

registerProcessor('pcm-capture', PcmCaptureProcessor);
