import assert from 'node:assert/strict';
import {
  normalizePeak,
  preprocessAudioForAsr,
  removeDcAndHighPass,
  trimSilenceVad,
} from '../js/audio_preprocess.js';

const SR = 16000;

function makeSine(seconds, freqHz, amp = 0.25, dcOffset = 0) {
  const n = Math.floor(SR * seconds);
  const out = new Float32Array(n);
  for (let i = 0; i < n; i += 1) {
    out[i] = dcOffset + amp * Math.sin((2 * Math.PI * freqHz * i) / SR);
  }
  return out;
}

// 1. DC offset removal + high-pass filter suppresses DC bias
{
  const dcBiased = makeSine(0.5, 440, 0.2, 0.35);
  const filtered = removeDcAndHighPass(dcBiased, SR, 80);
  let mean = 0;
  for (let i = 0; i < filtered.length; i += 1) mean += filtered[i];
  mean /= filtered.length;
  assert.ok(Math.abs(mean) < 0.01, `DC offset should be removed, got mean=${mean}`);
}

// 2. Adaptive VAD trims leading & trailing silence while preserving speech
{
  const leadSilence = new Float32Array(SR * 1.2); // 1.2s dead air
  const speech = makeSine(0.6, 300, 0.25);        // 0.6s speech
  const trailSilence = new Float32Array(SR * 1.2); // 1.2s dead air
  const full = new Float32Array(leadSilence.length + speech.length + trailSilence.length);
  full.set(speech, leadSilence.length);

  const res = trimSilenceVad(full, { sampleRate: SR, minSpeechRms: 0.008 });
  assert.equal(res.hasSpeech, true);
  assert.ok(res.trimmedRatio > 0.5, `Expected >50% silence trimmed, got ${res.trimmedRatio}`);
  assert.ok(res.samples.length >= speech.length, 'Speech segment must not be clipped');
}

// 3. Pure low-level noise is rejected as no speech
{
  const quietNoise = new Float32Array(SR * 1.0);
  for (let i = 0; i < quietNoise.length; i += 1) {
    quietNoise[i] = ((i % 7) - 3) * 0.0005;
  }
  const res = preprocessAudioForAsr(quietNoise, { sampleRate: SR, minSpeechRms: 0.008 });
  assert.equal(res.hasSpeech, false);
  assert.equal(res.samples.length, 0);
}

// 4. Peak normalization scales quiet speech cleanly without clipping
{
  const quietSpeech = makeSine(0.4, 350, 0.15);
  const norm = normalizePeak(quietSpeech, 0.9, 6.0);
  let peak = 0;
  for (let i = 0; i < norm.length; i += 1) peak = Math.max(peak, Math.abs(norm[i]));
  assert.ok(peak >= 0.85 && peak <= 0.95, `Expected peak near 0.9, got ${peak}`);
}

console.log('PASS: 4/4 audio_preprocess tests succeeded.');
