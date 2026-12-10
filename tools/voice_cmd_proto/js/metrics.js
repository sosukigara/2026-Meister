import { CONFIG } from './config.js';

// 未計測の値を 0 と書くと「0ms で動いた」と誤読されるため、区切り文字を返す。
const DASH = '—';

export function summarizeHistory(items) {
  if (!Array.isArray(items)) {
    return { count: 0, byIntent: {}, unknownRate: 0, avgConfidence: 0 };
  }
  const recent = items.slice(0, CONFIG.maxHistoryItems);
  const byIntent = {};
  let totalConfidence = 0;
  let unknowns = 0;

  for (const item of recent) {
    const intent = item?.result?.intent ?? 'unknown';
    const confidence = Number(item?.result?.confidence) || 0;
    byIntent[intent] = (byIntent[intent] ?? 0) + 1;
    totalConfidence += confidence;
    if (intent === 'unknown') unknowns += 1;
  }

  const count = recent.length;
  return {
    count,
    byIntent,
    unknownRate: count ? (unknowns / count) * 100 : 0,
    avgConfidence: count ? (totalConfidence / count) * 100 : 0,
  };
}

export function formatMs(value) {
  if (!Number.isFinite(value) || value <= 0) return DASH;
  if (value < 1) return '<1ms';
  return `${Math.round(value)}ms`;
}

export function formatCount(value) {
  if (!Number.isFinite(value) || value <= 0) return DASH;
  return String(Math.round(value));
}

export function formatPercent(value) {
  if (!Number.isFinite(value)) return DASH;
  return `${Math.round(value)}%`;
}

export function describeFlags(command) {
  if (!command) return 'なし';
  const flags = [];
  if (command.distance_inferred || command.angle_inferred) flags.push('推定');
  if (command.clamped) flags.push('クランプ');
  return flags.length > 0 ? flags.join('・') : 'なし';
}

// 詳細パネルは「最新の1回」だけを表示する。音声の計測値を手入力の行に
// 引き継ぐと、判定と計測が別の変換から混ざって読めてしまう。
export function buildReadout(item, session) {
  const zero = {
    elapsedMs: 0, partialMs: 0, requestSeq: 0, sampleCount: 0, rms: 0,
    parseMs: 0, e2eMs: 0, audioChunks: 0, avgRms: 0, clippedChunks: 0,
    partialCount: 0, firstPartialMs: 0, result: null,
  };
  if (!item) return zero;
  return {
    elapsedMs: Number(item.elapsedMs) || 0,
    partialMs: item.source === 'voice' ? (Number(session?.lastPartialMs) || 0) : 0,
    requestSeq: Number(item.requestSeq) || 0,
    sampleCount: Number(item.sampleCount) || 0,
    rms: Number(item.rms) || 0,
    parseMs: Number(item.parseMs) || 0,
    e2eMs: Number(item.e2eMs) || 0,
    audioChunks: Number(item.audioChunks) || 0,
    avgRms: Number(item.avgRms) || 0,
    clippedChunks: Number(item.clippedChunks) || 0,
    partialCount: Number(item.partialCount) || 0,
    firstPartialMs: Number(item.firstPartialMs) || 0,
    result: item.result ?? null,
  };
}
