import { CONFIG } from './config.js';
import { parseCommand } from './nlu.js';
import { OfflineSttEngine } from './stt_engine.js';
import { summarizeHistory, formatMs, formatCount, formatPercent, describeFlags, buildReadout } from './metrics.js';

const el = {
  statusBadge: document.getElementById('status-badge'),
  statusMessage: document.getElementById('status-message'),
  reloadBtn: document.getElementById('reload-btn'),
  modelSelect: document.getElementById('model-select'),
  gainSlider: document.getElementById('gain-slider'),
  gainValue: document.getElementById('gain-value'),
  levelFill: document.getElementById('level-fill'),
  pttBtn: document.getElementById('ptt-btn'),
  pttSubtext: document.getElementById('ptt-subtext'),
  partialText: document.getElementById('partial-text'),
  partialPreview: document.getElementById('partial-preview'),
  finalText: document.getElementById('final-text'),
  normalizedText: document.getElementById('normalized-text'),
  jsonOutput: document.getElementById('json-output'),
  intentBadge: document.getElementById('intent-badge'),
  copyBtn: document.getElementById('copy-btn'),
  manualForm: document.getElementById('manual-form'),
  manualInput: document.getElementById('manual-input'),
  presetContainer: document.getElementById('preset-buttons'),
  historyList: document.getElementById('history-list'),
  clearHistoryBtn: document.getElementById('clear-history-btn'),
  detailFinalMs: document.getElementById('detail-final-ms'),
  detailPartialMs: document.getElementById('detail-partial-ms'),
  detailRequest: document.getElementById('detail-request'),
  detailDuration: document.getElementById('detail-duration'),
  detailSamples: document.getElementById('detail-samples'),
  detailPeakRms: document.getElementById('detail-peak-rms'),
  detailConfidence: document.getElementById('detail-confidence'),
  detailIntent: document.getElementById('detail-intent'),
  detailReason: document.getElementById('detail-reason'),
  detailFlags: document.getElementById('detail-flags'),
  detailCount: document.getElementById('detail-count'),
  detailIntents: document.getElementById('detail-intents'),
  detailUnknownRate: document.getElementById('detail-unknown-rate'),
  detailAvgConfidence: document.getElementById('detail-avg-confidence'),
  detailModel: document.getElementById('detail-model'),
  detailWasm: document.getElementById('detail-wasm'),
  detailSchema: document.getElementById('detail-schema'),
};

const metrics = {
  lastFinalMs: 0,
  lastPartialMs: 0,
  lastSamples: 0,
  requestSeq: 0,
  peakRms: 0,
};
let emptyReadout = null;

const historyItems = [];
const SOURCE_LABELS = Object.freeze({ voice: '音声', text: 'テキスト' });
let lastJsonString = '';
let pttActive = false;

const engine = new OfflineSttEngine({
  onStatus: setStatus,
  onLevel: updateMicLevel,
  onPartial: (text, elapsedMs) => {
    if (text && Number.isFinite(elapsedMs)) metrics.lastPartialMs = elapsedMs;
    el.partialText.textContent = text || '（聞き取り中...）';
    if (!text) {
      el.partialPreview.textContent = '待機';
      el.partialPreview.dataset.intent = 'unknown';
      return;
    }
    const preview = parseCommand(text);
    el.partialPreview.textContent =
      preview.intent === 'unknown' ? '推論中' : `予測: ${preview.intent.toUpperCase()}`;
    el.partialPreview.dataset.intent = preview.intent;
  },
  onFinal: (confirmedText, elapsedMs, sampleCount) => {
    metrics.lastFinalMs = Number.isFinite(elapsedMs) ? elapsedMs : 0;
    metrics.lastSamples = Number.isFinite(sampleCount) ? sampleCount : 0;
    metrics.requestSeq = engine.requestSeq;
    el.partialText.textContent = '—';
    el.partialPreview.textContent = '確定';
    el.partialPreview.dataset.intent = 'unknown';
    if (!confirmedText) {
      el.finalText.textContent = '（音声が検出されませんでした）';
      emptyReadout = {
        source: 'voice', elapsedMs: 0, partialMs: 0, requestSeq: 0,
        sampleCount: 0, rms: 0, result: null,
      };
      renderDetail();
      return;
    }
    handleUtterance(confirmedText, 'voice', {
      elapsedMs: metrics.lastFinalMs,
      partialMs: metrics.lastPartialMs,
      requestSeq: engine.requestSeq,
      sampleCount: metrics.lastSamples,
      rms: metrics.peakRms,
    });
  },
  onError: (err) => {
    setStatus('error', err.message || String(err));
  },
});

function updateMicLevel(rms) {
  const levelRms = Number.isFinite(rms) ? rms : 0;
  metrics.peakRms = Math.max(metrics.peakRms, levelRms);
  const pct = Math.min(100, Math.round(Math.min(1, levelRms * 3.2) * 100));
  el.levelFill.style.transform = `scaleX(${pct / 100})`;
  el.levelFill.dataset.hot = pct > 80 ? 'high' : pct > 35 ? 'mid' : 'low';
}

function setStatus(state, message) {
  const labels = {
    loading: '読込中',
    ready: '準備完了',
    listening: '録音中',
    processing: '確定中',
    error: 'エラー',
  };
  el.statusBadge.textContent = labels[state] || state;
  el.statusBadge.dataset.state = state;
  el.statusMessage.textContent = message;

  const canRecord = state === 'ready' || state === 'listening';
  el.pttBtn.disabled = !canRecord;
  el.modelSelect.disabled = state === 'loading' || state === 'listening' || state === 'processing';
  el.pttBtn.classList.toggle('is-recording', state === 'listening');
  el.reloadBtn.hidden = state !== 'error';
  el.pttSubtext.textContent =
    state === 'listening'
      ? 'ボタンを離すと確定します'
      : canRecord
        ? '押している間だけ録音 / Space キー長押し対応'
        : 'モデルの読込が完了すると使えます';
}

function handleUtterance(rawText, source, timing = {}) {
  const result = parseCommand(rawText);
  const formatted = JSON.stringify(result, null, 2);
  lastJsonString = formatted;
  const measured = {
    elapsedMs: Number.isFinite(timing.elapsedMs) ? timing.elapsedMs : 0,
    partialMs: Number.isFinite(timing.partialMs) ? timing.partialMs : 0,
    requestSeq: Number.isFinite(timing.requestSeq) ? timing.requestSeq : 0,
    sampleCount: Number.isFinite(timing.sampleCount) ? timing.sampleCount : 0,
    rms: Number.isFinite(timing.rms) ? timing.rms : 0,
  };
  emptyReadout = null;

  el.finalText.textContent = result.raw_text || '—';
  el.normalizedText.textContent = result.normalized_text || '—';
  el.jsonOutput.textContent = formatted;
  el.intentBadge.textContent = result.intent.toUpperCase();
  el.intentBadge.dataset.intent = result.intent;
  el.copyBtn.disabled = false;

  historyItems.unshift({
    source,
    time: new Date().toLocaleTimeString('ja-JP', { hour12: false }),
    result,
    ...measured,
  });
  if (historyItems.length > CONFIG.maxHistoryItems) {
    historyItems.pop();
  }
  renderHistory();
  renderDetail();
}

function renderHistory() {
  el.historyList.innerHTML = '';
  if (historyItems.length === 0) {
    const empty = document.createElement('li');
    empty.className = 'history-empty';
    empty.textContent = '履歴はまだありません';
    el.historyList.appendChild(empty);
    return;
  }

  for (const item of historyItems) {
    const li = document.createElement('li');
    li.className = 'history-item';

    const meta = document.createElement('div');
    meta.className = 'history-meta';
    const badge = document.createElement('span');
    badge.className = 'intent-pill';
    badge.dataset.intent = item.result.intent;
    badge.textContent = item.result.intent.toUpperCase();
    const info = document.createElement('span');
    info.textContent = `${item.time} [${SOURCE_LABELS[item.source] || item.source}] ${item.result.raw_text}`;
    const metric = document.createElement('span');
    metric.className = 'history-metric';
    metric.textContent = `${formatMs(item.elapsedMs)} · ${formatPercent(item.result.confidence * 100)}`;
    meta.append(badge, info, metric);

    const summary = document.createElement('code');
    summary.className = 'history-json';
    summary.textContent = JSON.stringify(item.result.command);

    li.append(meta, summary);
    el.historyList.appendChild(li);
  }
}

async function beginPtt() {
  if (pttActive || !engine.isReady) return;
  pttActive = true;
  metrics.peakRms = 0;
  metrics.lastPartialMs = 0;
  el.partialText.textContent = '（聞き取り中...）';
  try {
    await engine.startListening();
    if (!pttActive) engine.stopListening();
  } catch (err) {
    pttActive = false;
    setStatus('error', err.message || String(err));
  }
}

function endPtt() {
  if (!pttActive) return;
  pttActive = false;
  engine.stopListening();
}

function isTypingInField() {
  const tag = document.activeElement?.tagName;
  return (
    tag === 'INPUT' ||
    tag === 'TEXTAREA' ||
    tag === 'SELECT' ||
    Boolean(document.activeElement?.isContentEditable)
  );
}

function bindEvents() {
  for (const model of CONFIG.availableModels) {
    const opt = document.createElement('option');
    opt.value = model.id;
    opt.textContent = model.label;
    el.modelSelect.appendChild(opt);
  }
  el.modelSelect.value = CONFIG.defaultModelId;
  el.modelSelect.addEventListener('change', () => {
    initEngine(el.modelSelect.value);
  });

  el.gainSlider.min = String(CONFIG.minMicGain);
  el.gainSlider.max = String(CONFIG.maxMicGain);
  el.gainSlider.value = String(CONFIG.defaultMicGain);
  el.gainValue.textContent = `${CONFIG.defaultMicGain.toFixed(1)}x`;
  el.gainSlider.addEventListener('input', () => {
    const val = Number.parseFloat(el.gainSlider.value);
    el.gainValue.textContent = `${val.toFixed(1)}x`;
    engine.setMicGain(val);
  });

  el.pttBtn.addEventListener('pointerdown', (e) => {
    if (e.button !== 0 && e.pointerType === 'mouse') return;
    e.preventDefault();
    el.pttBtn.setPointerCapture(e.pointerId);
    beginPtt();
  });

  const stopHandler = (e) => {
    if (e.pointerId !== undefined && el.pttBtn.hasPointerCapture(e.pointerId)) {
      el.pttBtn.releasePointerCapture(e.pointerId);
    }
    endPtt();
  };
  el.pttBtn.addEventListener('pointerup', stopHandler);
  el.pttBtn.addEventListener('pointercancel', stopHandler);
  el.pttBtn.addEventListener('lostpointercapture', () => endPtt());

  window.addEventListener('keydown', (e) => {
    if (e.code !== 'Space' || e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
    if (isTypingInField()) return;
    e.preventDefault();
    beginPtt();
  });

  window.addEventListener('keyup', (e) => {
    if (e.code !== 'Space') return;
    if (isTypingInField()) return;
    e.preventDefault();
    endPtt();
  });

  el.manualForm.addEventListener('submit', (e) => {
    e.preventDefault();
    const text = el.manualInput.value.trim();
    if (!text) return;
    handleUtterance(text, 'text');
  });

  el.presetContainer.addEventListener('click', (e) => {
    const btn = e.target.closest('button[data-phrase]');
    if (!btn) return;
    const phrase = btn.dataset.phrase;
    el.manualInput.value = phrase;
    handleUtterance(phrase, 'text');
  });

  el.copyBtn.addEventListener('click', async () => {
    if (!lastJsonString) return;
    try {
      await navigator.clipboard.writeText(lastJsonString);
      el.copyBtn.textContent = 'コピーしました';
      window.setTimeout(() => {
        el.copyBtn.textContent = 'コピー';
      }, 1500);
    } catch (_) {
      el.copyBtn.textContent = 'コピー失敗';
    }
  });

  el.clearHistoryBtn.addEventListener('click', () => {
    historyItems.length = 0;
    emptyReadout = null;
    Object.assign(metrics, { lastFinalMs: 0, lastPartialMs: 0, lastSamples: 0, requestSeq: 0, peakRms: 0 });
    renderHistory();
    renderDetail();
  });

  el.reloadBtn.addEventListener('click', () => initEngine(el.modelSelect.value));
  window.addEventListener('beforeunload', () => engine.dispose());
}

async function initEngine(modelId = CONFIG.defaultModelId) {
  try {
    await engine.init(modelId);
    renderDetail();
  } catch (err) {
    setStatus('error', err.message || String(err));
    renderDetail();
  }
}

function renderDetail() {
  const stats = summarizeHistory(historyItems);
  const readout = buildReadout(historyItems[0] ?? emptyReadout, {
    lastPartialMs: metrics.lastPartialMs,
  });
  const latest = readout.result;

  el.detailFinalMs.textContent = formatMs(readout.elapsedMs);
  el.detailPartialMs.textContent = formatMs(readout.partialMs);
  el.detailRequest.textContent = formatCount(readout.requestSeq);
  el.detailDuration.textContent = readout.sampleCount > 0
    ? `${(readout.sampleCount / CONFIG.targetSampleRate).toFixed(2)} s`
    : '—';
  el.detailSamples.textContent = formatCount(readout.sampleCount);
  el.detailPeakRms.textContent = readout.rms > 0 ? readout.rms.toFixed(4) : '—';
  el.detailConfidence.textContent = latest ? formatPercent(latest.confidence * 100) : '—';
  el.detailIntent.textContent = latest ? latest.intent.toUpperCase() : '—';
  el.detailReason.textContent = latest?.reason ?? '—';
  el.detailFlags.textContent = latest ? describeFlags(latest.command) : '—';
  el.detailCount.textContent = String(stats.count);
  el.detailIntents.textContent = Object.entries(stats.byIntent)
    .sort((a, b) => b[1] - a[1])
    .map(([name, count]) => `${name} ${count}`)
    .join(' / ') || '—';
  el.detailUnknownRate.textContent = stats.count ? formatPercent(stats.unknownRate) : '—';
  el.detailAvgConfidence.textContent = stats.count ? formatPercent(stats.avgConfidence) : '—';
  el.detailModel.textContent = engine.modelId;
  el.detailWasm.textContent = engine.threadedWasm ? 'マルチ' : 'シングル';
  el.detailSchema.textContent = CONFIG.schemaVersion;
}

bindEvents();
renderHistory();
renderDetail();
initEngine();
