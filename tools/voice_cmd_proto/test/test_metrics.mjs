import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  summarizeHistory,
  formatMs,
  formatCount,
  formatPercent,
  describeFlags,
  buildReadout,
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

test('buildReadout: 手入力の行は直前の音声計測値を引き継がない', () => {
  const session = { lastPartialMs: 300 };
  const voice = buildReadout({
    source: 'voice', elapsedMs: 812, partialMs: 300, requestSeq: 7,
    sampleCount: 16000, rms: 0.12, result: { intent: 'move' },
  }, session);
  assert.equal(voice.elapsedMs, 812);
  assert.equal(voice.partialMs, 300);
  assert.equal(voice.sampleCount, 16000);

  const text = buildReadout({
    source: 'text', elapsedMs: 0, partialMs: 0, requestSeq: 0,
    sampleCount: 0, rms: 0, result: { intent: 'stop' },
  }, session);
  assert.equal(text.elapsedMs, 0);
  assert.equal(text.partialMs, 0);
  assert.equal(text.sampleCount, 0);
});

test('buildReadout: 行が無い場合はすべて未計測を返す', () => {
  const readout = buildReadout(null, { lastPartialMs: 300 });
  assert.equal(readout.elapsedMs, 0);
  assert.equal(readout.partialMs, 0);
  assert.equal(readout.result, null);
});

test('buildReadout: 追加の計測値を最新の行からそのまま渡す', () => {
  const readout = buildReadout({
    source: 'voice', elapsedMs: 900, parseMs: 3, e2eMs: 4100,
    audioChunks: 31, avgRms: 0.12, clippedChunks: 2,
    partialCount: 4, firstPartialMs: 1300, result: { intent: 'move' },
  }, { lastPartialMs: 1200 });
  assert.equal(readout.parseMs, 3);
  assert.equal(readout.e2eMs, 4100);
  assert.equal(readout.audioChunks, 31);
  assert.equal(readout.avgRms, 0.12);
  assert.equal(readout.clippedChunks, 2);
  assert.equal(readout.partialCount, 4);
  assert.equal(readout.firstPartialMs, 1300);
});

test('formatMs: 正の値が 1ms 未満なら <1ms と表示する', () => {
  assert.equal(formatMs(0.4), '<1ms');
  assert.equal(formatMs(0.9), '<1ms');
  assert.equal(formatMs(1.2), '1ms');
});
