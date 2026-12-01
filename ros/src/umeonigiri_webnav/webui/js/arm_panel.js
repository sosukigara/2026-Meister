// SPDX-License-Identifier: MIT
'use strict';

import { getJson, postJson } from './api.js';

const ARM_LABELS = {
  OFFLINE: { label: '未接続', tone: 'idle' },
  INIT: { label: '初期化', tone: 'idle' },
  INIT_SCAN: { label: '初期探索', tone: 'warn' },
  SEARCHING: { label: '探索中', tone: 'ok' },
  PRE_GRASP: { label: '接近中', tone: 'ok' },
  VISUAL_ALIGN: { label: '位置合わせ', tone: 'ok' },
  GRASPING: { label: '把持中', tone: 'ok' },
  GRASP_MISSED: { label: '把持失敗', tone: 'warn' },
  LIFTING: { label: '持上げ中', tone: 'ok' },
  DROPPING: { label: '投下中', tone: 'ok' },
  RETURN_SCAN: { label: '復帰中', tone: 'ok' },
  RECOVERY: { label: 'リカバリ', tone: 'warn' },
  MISSION_COMPLETE: { label: '回収完了', tone: 'ok' },
};

function describeState(baseState) {
  return ARM_LABELS[baseState] || { label: baseState || '—', tone: 'idle' };
}

export function createArmPanel({
  badgeEl,
  stateEl,
  targetEl,
  collectedEl,
  accuracyEl,
  triggerEl,
  resetEl,
  onState,
  onNotice,
}) {
  let lastBaseState = '';
  let busy = false;
  let actionInFlight = false;

  function apply(status) {
    const available = Boolean(status && status.available);
    const baseState = available ? String(status.base_state || 'INIT') : 'OFFLINE';
    const rawState = available ? String(status.state || baseState) : 'OFFLINE';
    const meta = describeState(baseState);

    badgeEl.textContent = meta.label;
    badgeEl.dataset.tone = meta.tone;
    stateEl.textContent = rawState;
    targetEl.textContent = status && status.active_target ? status.active_target : '—';

    const tel = (status && status.telemetry && typeof status.telemetry === 'object')
      ? status.telemetry : {};
    const rawPicked = tel.picked_count ?? tel.collected_count;
    const rawTotal = tel.mission_total ?? tel.mission_target_count;
    const collected = Number.isFinite(rawPicked) ? rawPicked : null;
    const targetCount = Number.isFinite(rawTotal) ? rawTotal : 3;
    collectedEl.textContent = collected === null ? '—' : `${collected} / ${targetCount}`;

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
      baseState,
      label: meta.label,
      tone: meta.tone,
      collected,
      targetCount,
    });
  }

  async function poll() {
    if (busy) return;
    busy = true;
    try {
      const status = await getJson('/api/arm/status');
      apply(status);
    } catch {
      // Offline banner is handled by api.js.
    } finally {
      busy = false;
    }
  }

  async function runAction(path, label) {
    if (actionInFlight) return;
    actionInFlight = true;
    triggerEl.disabled = true;
    resetEl.disabled = true;
    try {
      const res = await postJson(path, {});
      if (res && res.arm) apply(res.arm);
      onNotice?.(`アーム: ${label} を送信しました`, 'ok');
    } catch (error) {
      onNotice?.(`アーム操作失敗 (${label}): ${error.message}`, 'error');
    } finally {
      actionInFlight = false;
      poll();
    }
  }

  triggerEl.addEventListener('click', () => runAction('/api/arm/trigger', '自動把持 開始'));
  resetEl.addEventListener('click', () => runAction('/api/arm/reset', '探索リセット'));

  return { poll };
}
