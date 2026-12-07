// SPDX-License-Identifier: MIT
'use strict';

import { getJson, postJson } from './api.js';

const SWITCH_TIMEOUT_MS = 45000;
const SAVE_TIMEOUT_MS = 30000;
const MAP_NAME = /^[A-Za-z0-9_-]{1,64}$/;

const MODE_LABELS = {
  mapping: '地図生成',
  localization: '保存地図ナビ',
  unknown: 'モード不明',
};

const MODE_TONES = {
  mapping: 'active',
  localization: 'ok',
  unknown: 'warn',
};

export function createModePanel({ badgeEl, switchEl, saveEl, nameEl, onNotice }) {
  let mode = 'unknown';
  let polling = false;
  let switching = false;
  let locked = false;

  function syncSwitch() {
    switchEl.disabled = switching || locked;
    switchEl.title = locked ? '航行中はモードを切り替えられません' : '';
  }

  function render(next) {
    mode = next;
    badgeEl.textContent = MODE_LABELS[next] ?? next;
    badgeEl.dataset.tone = MODE_TONES[next] ?? 'warn';
    const target = next === 'mapping' ? 'localization' : 'mapping';
    switchEl.textContent = target === 'localization' ? '保存地図ナビへ' : '地図生成へ戻す';
    switchEl.hidden = next !== 'mapping' && next !== 'localization';
    syncSwitch();
  }

  async function poll() {
    if (polling || switching) return;
    polling = true;
    try {
      const payload = await getJson('/api/mode');
      if (!switching) render(payload.mode);
    } catch {
      if (!switching) render('unknown');
    } finally {
      polling = false;
    }
  }

  switchEl.addEventListener('click', async () => {
    if (switching || locked) return;
    switching = true;
    syncSwitch();
    const target = mode === 'mapping' ? 'localization' : 'mapping';
    try {
      const payload = await postJson('/api/mode', { mode: target }, SWITCH_TIMEOUT_MS);
      render(payload.mode);
      onNotice(
        target === 'localization'
          ? '保存地図ナビに切り替えました'
          : '地図生成に切り替えました（地図は引き継ぎます）',
      );
    } catch (error) {
      onNotice(`切り替えできません: ${error.message}`, 'error');
      switching = false;
      await poll();
    } finally {
      switching = false;
      syncSwitch();
    }
  });

  nameEl.addEventListener('input', () => nameEl.removeAttribute('aria-invalid'));
  nameEl.addEventListener('keydown', (event) => {
    if (event.key !== 'Enter') return;
    // Ignore Enter during IME composition.
    if (event.isComposing) return;
    event.preventDefault();
    saveEl.click();
  });

  saveEl.addEventListener('click', async () => {
    if (saveEl.disabled) return;
    const name = nameEl.value.trim();
    if (name && !MAP_NAME.test(name)) {
      nameEl.setAttribute('aria-invalid', 'true');
      nameEl.focus();
      onNotice('地図名は英数字と _ - で入力してください', 'error');
      return;
    }
    saveEl.disabled = true;
    try {
      await postJson('/api/map/save', name ? { name } : {}, SAVE_TIMEOUT_MS);
      onNotice(name ? `地図 ${name} を保存しました` : '地図を保存しました');
      nameEl.value = '';
    } catch (error) {
      onNotice(`保存できません: ${error.message}`, 'error');
    } finally {
      saveEl.disabled = false;
    }
  });

  poll();

  return {
    poll,
    render,
    currentMode: () => mode,
    setLocked(next) {
      locked = Boolean(next);
      syncSwitch();
    },
  };
}
