// High-throughput browser-side DSP & adaptive energy/ZCR VAD for 16kHz PCM.
// Uses fused passes, O(F) histogram percentile estimation, and minimal typed-array allocations.

const HIST_BINS = 64;
const histScratch = new Uint16Array(HIST_BINS);
let workScratch = new Float32Array(0);
let rmsScratch = new Float32Array(0);
let zcrScratch = new Float32Array(0);

function ensureScratch(sampleCount, frameCount) {
  if (workScratch.length < sampleCount) {
    workScratch = new Float32Array(sampleCount);
  }
  if (rmsScratch.length < frameCount) {
    rmsScratch = new Float32Array(frameCount);
    zcrScratch = new Float32Array(frameCount);
  }
}

// O(F) 20th-percentile estimator using a 64-bin fixed histogram (avoids O(F log F) sort + allocation).
function estimateNoiseFloor20th(rmsList, numFrames) {
  let maxRms = 0;
  for (let f = 0; f < numFrames; f += 1) {
    if (rmsList[f] > maxRms) maxRms = rmsList[f];
  }
  if (maxRms <= 1e-6) return 0;

  histScratch.fill(0);
  const scale = (HIST_BINS - 1) / maxRms;
  for (let f = 0; f < numFrames; f += 1) {
    const rawBin = (rmsList[f] * scale) | 0;
    const bin = rawBin < 0 ? 0 : rawBin >= HIST_BINS ? HIST_BINS - 1 : rawBin;
    histScratch[bin] += 1;
  }

  const targetCount = Math.floor(numFrames * 0.2);
  let acc = 0;
  for (let b = 0; b < HIST_BINS; b += 1) {
    acc += histScratch[b];
    if (acc > targetCount) {
      return (b / (HIST_BINS - 1)) * maxRms;
    }
  }
  return maxRms * 0.2;
}

export function removeDcAndHighPass(samples, sampleRate = 16000, cutoffHz = 80) {
  if (!samples || samples.length === 0) return new Float32Array(0);
  const safeRate = Number.isFinite(sampleRate) && sampleRate > 0 ? sampleRate : 16000;
  const safeCutoff = Number.isFinite(cutoffHz) && cutoffHz > 0 ? cutoffHz : 80;
  const n = samples.length;

  let mean = 0;
  for (let i = 0; i < n; i += 1) {
    const s = samples[i];
    mean += Number.isFinite(s) ? s : 0;
  }
  mean /= n;

  const dt = 1 / safeRate;
  const rc = 1 / (2 * Math.PI * safeCutoff);
  const alpha = rc / (rc + dt);

  const out = new Float32Array(n);
  const s0 = Number.isFinite(samples[0]) ? samples[0] : 0;
  let prevX = s0 - mean;
  let prevY = 0;
  out[0] = 0;
  for (let i = 1; i < n; i += 1) {
    const raw = samples[i];
    const x = (Number.isFinite(raw) ? raw : 0) - mean;
    const y = alpha * (prevY + x - prevX);
    out[i] = y;
    prevX = x;
    prevY = y;
  }
  return out;
}

export function trimSilenceVad(samples, options = {}) {
  const sampleRate = options.sampleRate || 16000;
  const frameMs = options.frameMs || 20;
  const minSpeechRms = options.minSpeechRms ?? 0.008;
  const prePadMs = options.prePadMs ?? 160;
  const postPadMs = options.postPadMs ?? 220;

  const n = samples.length;
  const frameLen = Math.max(1, ((sampleRate * frameMs) / 1000) | 0);
  const numFrames = (n / frameLen) | 0;
  if (numFrames === 0) {
    return { samples: new Float32Array(0), hasSpeech: false, trimmedRatio: 1, noiseFloor: 0 };
  }

  ensureScratch(0, numFrames);
  const invFrameLen = 1 / frameLen;
  for (let f = 0; f < numFrames; f += 1) {
    const start = f * frameLen;
    const end = start + frameLen;
    let sumSq = 0;
    let crossings = 0;
    let prev = samples[start];
    for (let i = start; i < end; i += 1) {
      const s = samples[i];
      sumSq += s * s;
      if ((s >= 0 && prev < 0) || (s < 0 && prev >= 0)) crossings += 1;
      prev = s;
    }
    rmsScratch[f] = Math.sqrt(sumSq * invFrameLen);
    zcrScratch[f] = crossings * invFrameLen;
  }

  const noiseFloor = estimateNoiseFloor20th(rmsScratch, numFrames);
  const energyThreshold = Math.max(minSpeechRms, noiseFloor * 2.4 + 0.002);
  const fricativeThreshold = energyThreshold * 0.65;

  let firstActive = -1;
  let lastActive = -1;
  let activeFrames = 0;
  for (let f = 0; f < numFrames; f += 1) {
    const r = rmsScratch[f];
    const z = zcrScratch[f];
    if (r >= energyThreshold || (r >= fricativeThreshold && z >= 0.08 && z <= 0.45)) {
      if (firstActive === -1) firstActive = f;
      lastActive = f;
      activeFrames += 1;
    }
  }

  if (firstActive === -1 || activeFrames < 2) {
    return { samples: new Float32Array(0), hasSpeech: false, trimmedRatio: 1, noiseFloor };
  }

  const preSamples = ((sampleRate * prePadMs) / 1000) | 0;
  const postSamples = ((sampleRate * postPadMs) / 1000) | 0;
  const startSample = Math.max(0, firstActive * frameLen - preSamples);
  const endSample = Math.min(n, (lastActive + 1) * frameLen + postSamples);

  const trimmed = samples.slice(startSample, endSample);
  const trimmedRatio = 1 - trimmed.length / Math.max(1, n);
  return { samples: trimmed, hasSpeech: true, trimmedRatio, noiseFloor };
}

export function normalizePeak(samples, targetPeak = 0.9, maxGain = 6.0) {
  const n = samples.length;
  if (n === 0) return samples;

  let peak = 0;
  for (let i = 0; i < n; i += 1) {
    const a = samples[i] < 0 ? -samples[i] : samples[i];
    if (a > peak) peak = a;
  }
  if (peak < 1e-5) return samples;

  const gain = Math.min(maxGain, targetPeak / peak);
  if (Math.abs(gain - 1) < 0.05) return samples;

  const out = new Float32Array(n);
  for (let i = 0; i < n; i += 1) {
    const v = samples[i] * gain;
    out[i] = v > 1 ? 1 : v < -1 ? -1 : v;
  }
  return out;
}

// Fused pipeline: reuses scratch buffers for DC/HPF + frame RMS/ZCR and allocates only the final trimmed output.
export function preprocessAudioForAsr(rawSamples, options = {}) {
  if (!rawSamples || rawSamples.length === 0) {
    return { samples: new Float32Array(0), hasSpeech: false, trimmedRatio: 1, noiseFloor: 0 };
  }
  const n = rawSamples.length;
  const sampleRate =
    Number.isFinite(options.sampleRate) && options.sampleRate > 0 ? options.sampleRate : 16000;
  const frameMs = Number.isFinite(options.frameMs) && options.frameMs > 0 ? options.frameMs : 20;
  const minSpeechRms = options.minSpeechRms ?? 0.008;
  const prePadMs = options.prePadMs ?? 160;
  const postPadMs = options.postPadMs ?? 220;
  const cutoffHz =
    Number.isFinite(options.highPassHz) && options.highPassHz > 0 ? options.highPassHz : 80;
  const targetPeak = options.targetPeak ?? 0.9;
  const maxGain = options.maxGain ?? 6.0;

  const frameLen = Math.max(1, ((sampleRate * frameMs) / 1000) | 0);
  const numFrames = (n / frameLen) | 0;
  if (numFrames === 0) {
    return { samples: new Float32Array(0), hasSpeech: false, trimmedRatio: 1, noiseFloor: 0 };
  }

  ensureScratch(n, numFrames);

  let mean = 0;
  for (let i = 0; i < n; i += 1) {
    const s = rawSamples[i];
    mean += Number.isFinite(s) ? s : 0;
  }
  mean /= n;

  const dt = 1 / sampleRate;
  const rc = 1 / (2 * Math.PI * cutoffHz);
  const alpha = rc / (rc + dt);
  const invFrameLen = 1 / frameLen;

  const s0 = Number.isFinite(rawSamples[0]) ? rawSamples[0] : 0;
  let prevX = s0 - mean;
  let prevY = 0;
  workScratch[0] = 0;

  // Fused pass: high-pass filter + per-frame RMS & ZCR in one sequential scan.
  let idx = 0;
  for (let f = 0; f < numFrames; f += 1) {
    let sumSq = 0;
    let crossings = 0;
    let prevOut = f === 0 ? 0 : workScratch[idx - 1];
    for (let k = 0; k < frameLen; k += 1, idx += 1) {
      let y = 0;
      if (idx > 0) {
        const raw = rawSamples[idx];
        const x = (Number.isFinite(raw) ? raw : 0) - mean;
        y = alpha * (prevY + x - prevX);
        prevX = x;
        prevY = y;
        workScratch[idx] = y;
      }
      sumSq += y * y;
      if ((y >= 0 && prevOut < 0) || (y < 0 && prevOut >= 0)) crossings += 1;
      prevOut = y;
    }
    rmsScratch[f] = Math.sqrt(sumSq * invFrameLen);
    zcrScratch[f] = crossings * invFrameLen;
  }
  for (; idx < n; idx += 1) {
    const raw = rawSamples[idx];
    const x = (Number.isFinite(raw) ? raw : 0) - mean;
    const y = alpha * (prevY + x - prevX);
    prevX = x;
    prevY = y;
    workScratch[idx] = y;
  }

  const noiseFloor = estimateNoiseFloor20th(rmsScratch, numFrames);
  const energyThreshold = Math.max(minSpeechRms, noiseFloor * 2.4 + 0.002);
  const fricativeThreshold = energyThreshold * 0.65;

  let firstActive = -1;
  let lastActive = -1;
  let activeFrames = 0;
  for (let f = 0; f < numFrames; f += 1) {
    const r = rmsScratch[f];
    const z = zcrScratch[f];
    if (r >= energyThreshold || (r >= fricativeThreshold && z >= 0.08 && z <= 0.45)) {
      if (firstActive === -1) firstActive = f;
      lastActive = f;
      activeFrames += 1;
    }
  }

  if (firstActive === -1 || activeFrames < 2) {
    return { samples: new Float32Array(0), hasSpeech: false, trimmedRatio: 1, noiseFloor };
  }

  const preSamples = ((sampleRate * prePadMs) / 1000) | 0;
  const postSamples = ((sampleRate * postPadMs) / 1000) | 0;
  const startSample = Math.max(0, firstActive * frameLen - preSamples);
  const endSample = Math.min(n, (lastActive + 1) * frameLen + postSamples);
  const outLen = endSample - startSample;

  let peak = 0;
  for (let i = startSample; i < endSample; i += 1) {
    const a = workScratch[i] < 0 ? -workScratch[i] : workScratch[i];
    if (a > peak) peak = a;
  }
  const gain = peak >= 1e-5 ? Math.min(maxGain, targetPeak / peak) : 1;
  const applyGain = Math.abs(gain - 1) >= 0.05;

  const out = new Float32Array(outLen);
  if (applyGain) {
    for (let i = 0; i < outLen; i += 1) {
      const v = workScratch[startSample + i] * gain;
      out[i] = v > 1 ? 1 : v < -1 ? -1 : v;
    }
  } else {
    out.set(workScratch.subarray(startSample, endSample));
  }

  return {
    samples: out,
    hasSpeech: true,
    trimmedRatio: 1 - outLen / Math.max(1, n),
    noiseFloor,
  };
}
