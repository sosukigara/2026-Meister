import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  summarizeHistory,
  formatMs,
  formatCount,
  formatPercent,
  describeFlags,
} from '../js/metrics.js';

test('formatMs: 0 と非数は — にし、実測値は ms 付きで返す', () => {
  assert.equal(formatMs(0), '—');
  assert.equal(formatMs(Number.NaN), '—');
  assert.equal(formatMs(812), '812ms');
});

test('formatCount: 0 は — にし、サンプル数は整数で返す', () => {
  assert.equal(formatCount(0), '—');
  assert.equal(formatCount(16000), '16000');
});

test('formatPercent: 信頼度を整数パーセントで返す', () => {
  assert.equal(formatPercent(95), '95%');
  assert.equal(formatPercent(Number.NaN), '—');
});

test('summarizeHistory: 31 件を渡しても最新 30 件だけを集計し、入力を破壊しない', () => {
  const items = [
    { result: { intent: 'unknown', confidence: 0 } },
    ...Array.from({ length: 30 }, () => ({
      result: { intent: 'move', confidence: 1 },
    })),
  ];

  const stats = summarizeHistory(items);

  assert.equal(items.length, 31);
  assert.equal(stats.count, 30);
  assert.equal(stats.byIntent.unknown, 1);
  assert.equal(stats.byIntent.move, 29);
  assert.ok(Math.abs(stats.unknownRate - 100 / 30) < 0.01);
  assert.ok(Math.abs(stats.avgConfidence - 2900 / 30) < 0.01);
});

test('summarizeHistory: 空の履歴は 0 件・0% を返す', () => {
  const stats = summarizeHistory([]);
  assert.equal(stats.count, 0);
  assert.equal(stats.unknownRate, 0);
  assert.equal(stats.avgConfidence, 0);
});

test('describeFlags: フラグが無いコマンドは なし、推定とクランプは連結する', () => {
  assert.equal(describeFlags(null), 'なし');
  assert.equal(describeFlags({ distance_inferred: false }), 'なし');
  assert.equal(describeFlags({ distance_inferred: true, clamped: true }), '推定・クランプ');
  assert.equal(describeFlags({ angle_inferred: true }), '推定');
});
