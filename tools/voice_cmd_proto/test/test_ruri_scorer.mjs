import assert from 'node:assert/strict';
import { RURI_CLASSES, flattenRuriPrototypes } from '../js/ruri_prototypes.js';
import { RuriVectorScorer, l2NormalizeInPlace } from '../js/ruri_scorer.js';
import { buildCommandForResolvedIntent } from '../js/nlu.js';

const { texts, classIndices, numClasses } = flattenRuriPrototypes();
const DIM = 256;
const matrix = new Float32Array(texts.length * DIM);

// Build orthonormal basis vectors per class for deterministic unit verification.
for (let p = 0; p < texts.length; p += 1) {
  const cIdx = classIndices[p];
  matrix[p * DIM + cIdx] = 1.0;
}

const scorer = new RuriVectorScorer(matrix, DIM, classIndices, numClasses);

// 1. High-similarity abstract utterance maps to move_backward ("もう少し距離をとって")
{
  const backIdx = RURI_CLASSES.findIndex((c) => c.id === 'move_backward');
  const q = new Float32Array(DIM);
  q[backIdx] = 0.92;
  q[0] = 0.1;
  l2NormalizeInPlace(q);

  const match = scorer.classify(q);
  assert.ok(match);
  assert.equal(match.id, 'move_backward');

  const cmd = buildCommandForResolvedIntent(
    match,
    'もう少し距離をとって',
    'もう少し距離をとって',
    new Date('2026-11-30T00:00:00Z'),
    'ruri-v3-30m'
  );
  assert.equal(cmd.intent, 'move');
  assert.equal(cmd.command.direction, 'backward');
  assert.equal(cmd.command.distance_m, 0.2);
  assert.equal(cmd.command.linear_x_m, -0.2);
  assert.equal(cmd.nlu_tier, 'ruri-v3-30m');
}

// 2. Negative chatter class rejects non-command speech even if a robot class has moderate score
{
  const negIdx = RURI_CLASSES.findIndex((c) => c.isNegative);
  const fwdIdx = RURI_CLASSES.findIndex((c) => c.id === 'move_forward');
  const q = new Float32Array(DIM);
  q[negIdx] = 0.85;
  q[fwdIdx] = 0.55;
  l2NormalizeInPlace(q);

  assert.equal(scorer.classify(q), null);
}

// 3. Ambiguous tie between two classes below 0.72 is rejected cleanly
{
  const q = new Float32Array(DIM);
  q[1] = 0.6;
  q[2] = 0.59;
  q[50] = 0.54;
  l2NormalizeInPlace(q);
  assert.equal(scorer.classify(q, { minScore: 0.52, minMargin: 0.03 }), null);
}

// 4. Work intent resolved by ruri-v3 preserves color, region, and object slots
{
  const graspIdx = RURI_CLASSES.findIndex((c) => c.id === 'work_grasp');
  const q = new Float32Array(DIM);
  q[graspIdx] = 1.0;

  const match = scorer.classify(q);
  const cmd = buildCommandForResolvedIntent(
    match,
    '目の前のオレンジのボトル頼む',
    '目の前のオレンジのボトル頼む',
    new Date('2026-11-30T00:00:00Z'),
    'ruri-v3-30m'
  );
  assert.equal(cmd.intent, 'work');
  assert.equal(cmd.command.action, 'grasp');
  assert.equal(cmd.command.target_region, 'front');
  assert.equal(cmd.command.target_color, 'orange');
  assert.equal(cmd.command.target_label, 'bottle');
}

console.log('PASS: 4/4 ruri_scorer tests succeeded.');
