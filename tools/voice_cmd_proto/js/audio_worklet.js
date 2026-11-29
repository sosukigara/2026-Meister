// AudioWorkletProcessor: captures mono mic PCM off the main thread, applies soft-limited gain,
// downsamples to 16kHz, and posts fixed-size chunks + RMS meter levels.

class PcmCaptureProcessor extends AudioWorkletProcessor {
  constructor(options) {
    super();
    const opts = (options && options.processorOptions) || {};
    this.targetRate = opts.targetSampleRate || 16000;
    this.chunkSize = opts.chunkSamples || 2048;
    this.gain = typeof opts.gain === 'number' ? opts.gain : 1.5;
    this.active = true;

    this.outBuffer = new Float32Array(this.chunkSize);
    this.outIndex = 0;
    this.resampleCarry = 0;
    this.sumSq = 0;
    this.levelCount = 0;

    this.port.onmessage = (event) => {
      const msg = event.data;
      if (!msg) return;
      if (msg.type === 'gain' && typeof msg.value === 'number') {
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
      this.port.postMessage({ type: 'chunk', samples: tail, rms: 0 }, [tail.buffer]);
    }
  }

  process(inputs) {
    if (!this.active) return false;
    const input = inputs[0];
    if (!input || input.length === 0 || !input[0]) return true;

    const channel = input[0];
    const ratio = sampleRate / this.targetRate;

    if (Math.abs(ratio - 1) < 0.001) {
      for (let i = 0; i < channel.length; i += 1) {
        this._pushSample(channel[i]);
      }
    } else {
      // Linear-interpolated downsampling from hardware rate (e.g. 48kHz) to 16kHz.
      let pos = this.resampleCarry;
      while (pos < channel.length) {
        const idx = Math.floor(pos);
        const frac = pos - idx;
        const s0 = channel[idx];
        const s1 = idx + 1 < channel.length ? channel[idx + 1] : s0;
        this._pushSample(s0 + (s1 - s0) * frac);
        pos += ratio;
      }
      this.resampleCarry = pos - channel.length;
    }

    return true;
  }

  _pushSample(raw) {
    // Soft saturation prevents harsh digital clipping when software gain boosts loud voices.
    const sample = Math.tanh(raw * this.gain);
    this.outBuffer[this.outIndex] = sample;
    this.outIndex += 1;
    this.sumSq += sample * sample;
    this.levelCount += 1;

    if (this.outIndex >= this.chunkSize) {
      const rms = Math.sqrt(this.sumSq / Math.max(1, this.levelCount));
      const chunk = this.outBuffer;
      this.outBuffer = new Float32Array(this.chunkSize);
      this.outIndex = 0;
      this.sumSq = 0;
      this.levelCount = 0;
      this.port.postMessage({ type: 'chunk', samples: chunk, rms }, [chunk.buffer]);
    }
  }
}

registerProcessor('pcm-capture', PcmCaptureProcessor);
