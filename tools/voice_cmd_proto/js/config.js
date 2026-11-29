// Single source of truth for Phase 1 offline voice command prototype settings (AGENTS.md R2).

export const CONFIG = Object.freeze({
  schemaVersion: '1.0',
  modelUrl: './assets/vosk-model-small-ja-0.22.tar.gz',
  workletUrl: './js/audio_worklet.js',
  // Vosk logLevel: -1 = Warning (keeps console clean without hiding errors).
  voskLogLevel: -1,
  targetSampleRate: 16000,
  // 2048 samples @ 16kHz = 128ms chunks for responsive partial results and low release latency.
  workletChunkSamples16k: 2048,
  fallbackBufferSize: 2048,
  defaultMicGain: 1.5,
  minMicGain: 0.5,
  maxMicGain: 3.0,
  useGrammarByDefault: true,
  // Maximum wait after retrieveFinalResult() before falling back to last partial text.
  finalResultTimeoutMs: 450,
  defaultDistanceM: 0.5,
  // Safety upper bounds so an ASR numeric glitch cannot emit extreme motion commands.
  maxDistanceM: 10.0,
  defaultTurnDeg: 90,
  maxTurnDeg: 360,
  vagueDistancesM: Object.freeze({
    もうちょっと: 0.2,
    もうちょい: 0.2,
    もうすこし: 0.2,
    もう少し: 0.2,
    ちょっとだけ: 0.2,
    ちょっと: 0.3,
    ちょい: 0.3,
    すこし: 0.3,
    少し: 0.3,
    わずかに: 0.2,
    大きく: 1.5,
    かなり: 1.5,
    いっぱい: 1.5,
    たくさん: 1.5,
  }),
  vagueAnglesDeg: Object.freeze({
    もうちょっと: 15,
    もうちょい: 15,
    もうすこし: 15,
    もう少し: 15,
    ちょっとだけ: 15,
    ちょっと: 30,
    ちょい: 30,
    すこし: 30,
    少し: 30,
    大きく: 120,
    かなり: 120,
  }),
  maxHistoryItems: 30,
});
