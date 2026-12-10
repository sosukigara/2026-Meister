import assert from 'node:assert/strict';
import {
  preprocessAudioForAsr,
  removeDcAndHighPass,
  trimSilenceVad,
} from '../js/audio_preprocess.js';
import { summarizeHistory } from '../js/metrics.js';
import { parseCommand } from '../js/nlu.js';
import { RURI_CLASSES, flattenRuriPrototypes } from '../js/ruri_prototypes.js';
import { RuriVectorScorer, l2NormalizeInPlace } from '../js/ruri_scorer.js';

// 1. parseCommand LRU cache must not share mutable nested objects across callers
{
  const first = parseCommand('前に30センチ進んで', new Date('2026-12-01T00:00:00Z'));
  assert.equal(first.intent, 'move');
  assert.equal(first.command.distance_m, 0.3);
  first.command.distance_m = 99.0;
  first.intent = 'corrupted';

  const second = parseCommand('前に30センチ進んで', new Date('2026-12-01T00:00:01Z'));
  assert.equal(second.intent, 'move');
  assert.equal(second.command.distance_m, 0.3);
}

// 2. Sequence parseCommand results also clone nested steps[] cleanly
{
  const first = parseCommand('前に30センチ進んでから右に90度回って', new Date('2026-12-01T00:00:00Z'));
  assert.equal(first.intent, 'sequence');
  assert.ok(Array.isArray(first.command.steps) && first.command.steps.length >= 2);
  first.command.steps[0].distance_m = 42.0;

  const second = parseCommand('前に30センチ進んでから右に90度回って', new Date('2026-12-01T00:00:01Z'));
  assert.equal(second.intent, 'sequence');
  assert.notEqual(second.command.steps[0].distance_m, 42.0);
}

// 3. Audio preprocess handles non-finite samples and invalid sampleRate without producing NaN
{
  const dirty = new Float32Array([0.1, Number.NaN, 0.2, Number.POSITIVE_INFINITY, -0.1, Number.NEGATIVE_INFINITY]);
  const filtered = removeDcAndHighPass(dirty, 16000, 80);
  for (let i = 0; i < filtered.length; i += 1) {
    assert.ok(Number.isFinite(filtered[i]), `filtered[${i}] must be finite`);
  }

  const badRate = trimSilenceVad(new Float32Array(3200), { sampleRate: 0 });
  assert.equal(badRate.hasSpeech, false);
  assert.equal(badRate.samples.length, 0);

  const asr = preprocessAudioForAsr(dirty, { sampleRate: -1 });
  assert.equal(asr.hasSpeech, false);
  assert.equal(asr.samples.length, 0);
}

// 4. l2NormalizeInPlace rejects out-of-bounds slices and aborts cleanly on NaN without corrupting finite lanes
{
  const valid = new Float32Array([0, 3, 4]);
  l2NormalizeInPlace(valid, 0, 3);
  assert.equal(valid[0], 0);
  assert.ok(Math.abs(valid[1] - 0.6) < 1e-6);
  assert.ok(Math.abs(valid[2] - 0.8) < 1e-6);

  const dirty = new Float32Array([Number.NaN, 3, 4]);
  l2NormalizeInPlace(dirty, 0, 3);
  assert.equal(dirty[1], 3);
  assert.equal(dirty[2], 4);

  // Out-of-bounds offset/len should no-op rather than throw or corrupt elements
  const intact = new Float32Array([1, 2]);
  l2NormalizeInPlace(intact, -1, 2);
  l2NormalizeInPlace(intact, 1, 5);
  assert.deepEqual(Array.from(intact), [1, 2]);
}

// 5. RuriVectorScorer validates constructor dimensions and guards short/NaN queries
{
  assert.throws(() => new RuriVectorScorer(new Float32Array(4), 0, new Int32Array(1), 1), RangeError);
  assert.throws(() => new RuriVectorScorer(new Float32Array(3), 2, new Int32Array(2), 1), RangeError);
  assert.throws(() => new RuriVectorScorer(new Float32Array(4), 2, new Int32Array([99, 0]), 2), RangeError);
  assert.throws(() => new RuriVectorScorer(new Float32Array(4), 2, new Int32Array([-1, 0]), 2), RangeError);

  const { texts, classIndices, numClasses } = flattenRuriPrototypes();
  const dim = RURI_CLASSES.length + 4;
  const matrix = new Float32Array(texts.length * dim);
  for (let p = 0; p < texts.length; p += 1) {
    matrix[p * dim + classIndices[p]] = 1.0;
  }
  const scorer = new RuriVectorScorer(matrix, dim, classIndices, numClasses);
  assert.equal(scorer.classify(null), null);
  assert.equal(scorer.classify(new Float32Array(dim - 1)), null);

  const nanQuery = new Float32Array(dim);
  nanQuery[0] = Number.NaN;
  assert.equal(scorer.classify(nanQuery), null);
}

// 6. summarizeHistory handles null/non-array gracefully
{
  assert.deepEqual(summarizeHistory(null), {
    count: 0,
    byIntent: {},
    unknownRate: 0,
    avgConfidence: 0,
  });
}

console.log('PASS: 6/6 hardening tests succeeded.');
