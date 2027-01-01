// SPDX-License-Identifier: MIT
'use strict';

import { getJson } from './api.js';

const STATE_LABELS = {
  starting: '初期化中',
  idle: '待機中',
  queued: '送信待ち',
  sending: '送信中',
  navigating: '移動中',
  succeeded: '到着',
  failed: '失敗',
  canceled: '停止',
  error: 'エラー',
};

const STATE_TONES = {
  starting: 'warn',
  idle: 'idle',
  queued: 'active',
  sending: 'active',
  navigating: 'active',
  succeeded: 'ok',
  failed: 'bad',
  canceled: 'warn',
  error: 'bad',
};

export const BUSY_STATES = new Set(['queued', 'sending', 'navigating']);

export function stateLabel(state) {
  return STATE_LABELS[state] ?? state;
}

export function stateTone(state) {
  return STATE_TONES[state] ?? 'idle';
}

export function createNavStatus({ badgeEl, messageEl, onState, onSignal }) {
  let current = null;
  let polling = false;

  function describe(status) {
    const text = status.message || STATE_LABELS[status.state] || status.state || '待機中';
    const hasIndex = /地点\s*\d+/.test(text);
    if (
      !hasIndex &&
      Number.isInteger(status.current_waypoint) &&
      Number.isInteger(status.waypoint_count)
    ) {
      return `${text} — 地点 ${status.current_waypoint + 1} / ${status.waypoint_count}`;
    }
    return text;
  }

  function render(status) {
    const label = STATE_LABELS[status.state] ?? (status.state || '待機中');
    const detail = describe(status);
    badgeEl.textContent = label;
    badgeEl.dataset.tone = STATE_TONES[status.state] ?? 'idle';
    messageEl.textContent = detail;
    messageEl.title = detail;
    // Keep role=status node in DOM for screen readers when label matches.
    messageEl.classList.toggle('visually-hidden', detail === label);
    onSignal(status);
  }

  async function poll() {
    if (document.hidden || polling) return;
    polling = true;
    try {
      const status = await getJson('/api/status');
      render(status);
      // Notify only on state/message transitions.
      if (!current || current.state !== status.state || current.message !== status.message) {
        onState(status, current);
      }
      current = status;
    } catch (error) {
    } finally {
      polling = false;
    }
  }

  return { poll, get: () => current };
}
