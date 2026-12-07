import test from 'node:test';
import assert from 'node:assert/strict';
import { classifySemanticIntent } from '../js/nlu_semantic.js';

test('classifySemanticIntent: repeated n-grams keep cosine similarity <= 1.0', () => {
  const repeated = '前に進んで前に進んで前に進んで前に進んで';
  const res = classifySemanticIntent(repeated);
  assert.ok(res !== null, 'expected a semantic match');
  assert.equal(res.intent, 'move');
  assert.equal(res.direction, 'forward');
  assert.ok(
    res.similarity <= 1.0,
    `expected similarity <= 1.0 for repeated n-grams, got ${res.similarity}`
  );
});

test('classifySemanticIntent: exact prototype match stays <= 1.0', () => {
  const res = classifySemanticIntent('緊急停止');
  assert.ok(res !== null);
  assert.equal(res.intent, 'stop');
  assert.ok(res.similarity > 0.9 && res.similarity <= 1.0);
});
