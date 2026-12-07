// SPDX-License-Identifier: MIT
'use strict';

import { getJson, postJson } from './api.js';

function formatDuration(sec) {
  const total = Math.max(0, Math.floor(sec));
  const m = String(Math.floor(total / 60)).padStart(2, '0');
  const s = String(total % 60).padStart(2, '0');
  return `${m}:${s}`;
}

function formatBytes(bytes) {
  if (!Number.isFinite(bytes) || bytes <= 0) return '0 KB';
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(0)} KB`;
  if (bytes < 1024 * 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(1)} MB`;
  return `${(bytes / (1024 * 1024 * 1024)).toFixed(2)} GB`;
}

export function createRosbagControl({ buttonEl, labelEl, onNotice }) {
  let state = { available: false, recording: false };
  let polling = false;
  let inFlight = false;
  let stateSeq = 0;
  let lastReportedError = '';

  function render(next) {
    state = next || { available: false, recording: false };
    const available = Boolean(state.available);
    const recording = Boolean(state.recording);

    buttonEl.disabled = !available || inFlight;
    buttonEl.classList.toggle('is-recording', recording);
    buttonEl.setAttribute('aria-pressed', String(recording));

    if (!available) {
      labelEl.textContent = '録画不可';
      buttonEl.title = 'ROSBAG 録画機能は未接続です';
    } else if (recording) {
      const dur = formatDuration(state.elapsed_sec || 0);
      const sz = formatBytes(state.size_bytes || 0);
      labelEl.textContent = `REC ${dur} · ${sz}`;
      buttonEl.title = `録画中: ROSBAG/${state.active_bag || ''}（クリックまたは R で停止）`;
    } else {
      labelEl.textContent = '録画';
      const last = state.last_bag ? `（前回: ${state.last_bag}）` : '';
      buttonEl.title = `ROSBAG 録画を開始 -> ROSBAG/ (R)${last}`;
    }

    if (state.last_error && state.last_error !== lastReportedError) {
      lastReportedError = state.last_error;
      onNotice?.(`ROSBAG エラー: ${state.last_error}`, 'error');
    }
  }

  async function poll() {
    if (document.hidden || polling) return;
    polling = true;
    const seq = stateSeq;
    try {
      const payload = await getJson('/api/rosbag/status');
      if (seq === stateSeq) render(payload);
    } catch {
      // Offline banner is handled by api.js.
    } finally {
      polling = false;
    }
  }

  async function toggle() {
    if (inFlight || !state.available) return;
    inFlight = true;
    stateSeq += 1;
    buttonEl.disabled = true;
    const stopping = Boolean(state.recording);
    let renderedFromRes = false;
    try {
      if (stopping) {
        const res = await postJson('/api/rosbag/stop', {}, 15000);
        inFlight = false;
        if (res?.rosbag) {
          render(res.rosbag);
          renderedFromRes = true;
        }
        const saved = res?.rosbag?.last_bag || '';
        const sz = formatBytes(res?.rosbag?.size_bytes || 0);
        onNotice?.(`ROSBAG 録画を保存しました: ROSBAG/${saved} (${sz})`, 'ok');
      } else {
        const res = await postJson('/api/rosbag/start', {}, 10000);
        inFlight = false;
        if (res?.rosbag) {
          render(res.rosbag);
          renderedFromRes = true;
        }
        const name = res?.rosbag?.active_bag || '';
        onNotice?.(`ROSBAG 録画を開始しました: ROSBAG/${name}`, 'info');
      }
    } catch (error) {
      onNotice?.(`ROSBAG 操作失敗: ${error.message}`, 'error');
    } finally {
      inFlight = false;
      if (!renderedFromRes) {
        render(state);
      }
      await poll();
    }
  }

  buttonEl.addEventListener('click', toggle);

  return { poll, toggle };
}
