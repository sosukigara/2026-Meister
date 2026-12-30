// SPDX-License-Identifier: MIT

import { getJson, postJson } from './api.js';
import { createProgressSteps } from './progress_steps.js';

const ARM_LABELS = {
  OFFLINE: { label: '未接続', tone: 'idle' },
  INIT: { label: '初期化', tone: 'idle' },
  INIT_SCAN: { label: '初期探索', tone: 'warn' },
  SEARCHING: { label: '探索中', tone: 'ok' },
  STOPPING: { label: '停止中', tone: 'warn' },
  PRE_GRASP: { label: '接近中', tone: 'active' },
  VISUAL_ALIGN: { label: '位置合わせ', tone: 'active' },
  GRASPING: { label: '把持中', tone: 'active' },
  GRASP_MISSED: { label: '把持失敗', tone: 'warn' },
  LIFTING: { label: '持上げ中', tone: 'active' },
  DROPPING: { label: '投下中', tone: 'active' },
  RETURN_SCAN: { label: '復帰中', tone: 'active' },
  RECOVERY: { label: 'リカバリ', tone: 'warn' },
  MISSION_COMPLETE: { label: '回収完了', tone: 'ok' },
};

const PIPELINE_ORDER = [
  'SEARCHING',
  'PRE_GRASP',
  'VISUAL_ALIGN',
  'GRASPING',
  'LIFTING',
  'DROPPING',
  'RETURN_SCAN',
];

const PIPELINE_STEPS = [
  { id: 'SEARCHING', label: '探索' },
  { id: 'PRE_GRASP', label: '接近' },
  { id: 'VISUAL_ALIGN', label: '位置合' },
  { id: 'GRASPING', label: '把持' },
  { id: 'LIFTING', label: '持上' },
  { id: 'DROPPING', label: '投下' },
  { id: 'RETURN_SCAN', label: '復帰' },
];

function describeState(baseState) {
  return ARM_LABELS[baseState] || { label: baseState || '—', tone: 'idle' };
}

export function createArmPanel({
  badgeEl,
  stateEl,
  targetEl,
  collectedEl,
  accuracyEl,
  pipelineEl,
  progressEl,
  progressCountEl,
  progressBarEl,
  progressFillEl,
  triggerEl,
  resetEl,
  stopToggleEl,
  onState,
  onNotice,
}) {
  let lastBaseState = '';
  let lastStatus = null;
  let stopOnDetect = true;
  let busy = false;
  let actionInFlight = false;
  let stateSeq = 0;

  const progress = pipelineEl
    ? createProgressSteps({
        rootEl: progressEl || pipelineEl.parentElement || pipelineEl,
        listEl: pipelineEl,
        countEl: progressCountEl || null,
        barEl: progressBarEl || null,
        fillEl: progressFillEl || null,
        steps: PIPELINE_STEPS,
      })
    : null;

  function updatePipeline(baseState, available) {
    if (!progress) { return; }
    if (!available) {
      progress.render({ activeId: null, doneIds: [], complete: false });
      return;
    }
    if (baseState === 'MISSION_COMPLETE') {
      progress.render({ complete: true });
      return;
    }
    const activeIdx = PIPELINE_ORDER.indexOf(baseState);
    const activeId = activeIdx >= 0 ? baseState : null;
    const doneIds = activeIdx > 0 ? PIPELINE_ORDER.slice(0, activeIdx) : [];
    progress.render({ activeId, doneIds, complete: false });
  }

  function apply(status) {
    lastStatus = status;
    const available = Boolean(status && status.available);
    const baseState = available ? String(status.base_state || 'INIT') : 'OFFLINE';
    const rawState = available ? String(status.state || baseState) : 'OFFLINE';
    const meta = describeState(baseState);
    if (status && typeof status.stop_on_detect === 'boolean') {
      stopOnDetect = status.stop_on_detect;
    }

    const paused = !stopOnDetect && baseState === 'SEARCHING';
    badgeEl.textContent = paused ? '自動停止OFF' : meta.label;
    badgeEl.dataset.tone = paused ? 'idle' : meta.tone;
    stateEl.textContent = rawState;
    targetEl.textContent = status && status.active_target ? status.active_target : '—';
    updatePipeline(baseState, available);

    if (stopToggleEl) {
      stopToggleEl.setAttribute('aria-checked', String(stopOnDetect));
      stopToggleEl.disabled = !available || actionInFlight;
    }

    const tel = (status && status.telemetry && typeof status.telemetry === 'object')
      ? status.telemetry : {};
    const rawPicked = tel.picked_count ?? tel.collected_count;
    const rawTotal = tel.mission_total ?? tel.mission_target_count;
    const collected = Number.isFinite(rawPicked) ? rawPicked : null;
    const targetCount = Number.isFinite(rawTotal) ? rawTotal : 0;
    if (collected === null) {
      collectedEl.textContent = '—';
    } else if (targetCount > 0) {
      collectedEl.textContent = `${collected} / ${targetCount}`;
    } else {
      collectedEl.textContent = `${collected} 件`;
    }

    const lastRes = (status && status.last_grasp_result && typeof status.last_grasp_result === 'object')
      ? status.last_grasp_result : {};
    const rawAlign = tel.align_err_mm ?? tel.ibvs_err_mm;
    if (Number.isFinite(lastRes.d_xy_mm)) {
      const mark = lastRes.attached ? 'OK' : 'NG';
      accuracyEl.textContent = `${lastRes.d_xy_mm.toFixed(2)} mm (${mark})`;
    } else if (Number.isFinite(rawAlign)) {
      accuracyEl.textContent = `${rawAlign.toFixed(2)} mm`;
    } else {
      accuracyEl.textContent = '—';
    }

    triggerEl.disabled = !available || actionInFlight;
    resetEl.disabled = !available || actionInFlight;

    if (baseState !== lastBaseState && lastBaseState !== '') {
      onNotice?.(`アーム状態: ${meta.label} (${rawState})`, meta.tone === 'warn' ? 'warn' : 'info');
    }
    lastBaseState = baseState;

    onState?.({
      available,
      stopOnDetect,
      baseState,
      label: paused ? '自動停止OFF' : meta.label,
      tone: paused ? 'idle' : meta.tone,
      collected,
      targetCount,
    });
  }

  async function poll() {
    if (busy) { return; }
    busy = true;
    const seq = stateSeq;
    try {
      const status = await getJson('/api/arm/status');
      if (seq === stateSeq) { apply(status); }
    } catch {
      // Offline banner is handled by api.js.
    } finally {
      busy = false;
    }
  }

  async function runAction(path, label, payload = {}) {
    if (actionInFlight) { return; }
    actionInFlight = true;
    stateSeq += 1;
    triggerEl.disabled = true;
    resetEl.disabled = true;
    if (stopToggleEl) { stopToggleEl.disabled = true; }
    let appliedFromRes = false;
    try {
      const res = await postJson(path, payload);
      actionInFlight = false;
      if (res && res.arm) {
        apply(res.arm);
        appliedFromRes = true;
      }
      onNotice?.(`アーム: ${label}`, 'ok');
    } catch (error) {
      onNotice?.(`アーム操作失敗 (${label}): ${error.message}`, 'error');
    } finally {
      actionInFlight = false;
      if (!appliedFromRes && lastStatus) {
        apply(lastStatus);
      }
      poll();
    }
  }

  triggerEl.addEventListener('click', () => runAction('/api/arm/trigger', '自動把持 開始を送信しました'));
  resetEl.addEventListener('click', () => runAction('/api/arm/reset', '探索リセットを送信しました'));
  if (stopToggleEl) {
    stopToggleEl.addEventListener('click', () => {
      const next = !stopOnDetect;
      runAction('/api/arm/stop_on_detect', `検出時停止・回収を ${next ? 'ON' : 'OFF'} にしました`, { enabled: next });
    });
  }

  return { poll };
}
