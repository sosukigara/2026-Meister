// SPDX-License-Identifier: MIT
'use strict';

import { getJson, postJson } from './api.js';

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;
const DRIVE_HEARTBEAT_MS = 100;
const SUSP_THROTTLE_MS = 50;

const PRESETS = {
  flat: { rl: 0, rr: 0, bl: 0, br: 0, mode: 'sync', label: '平坦 (0°)' },
  lift: { rl: 18, rr: 18, bl: -14, br: -14, mode: 'sync', label: '前輪上げ' },
  climb: { rl: 12, rr: 12, bl: 18, br: 18, mode: 'sync', label: '登段姿勢' },
  descend: { rl: -12, rr: -12, bl: -18, br: -18, mode: 'sync', label: '下段姿勢' },
  diff: { rl: 16, rr: -16, bl: 10, br: -10, mode: 'differential', label: '左右差動' },
};

const PAD_DIRS = {
  fl: [1, 0.7],
  f: [1, 0],
  fr: [1, -0.7],
  l: [0, 1],
  r: [0, -1],
  bl: [-1, -0.7],
  b: [-1, 0],
  br: [-1, 0.7],
};

function fmtDeg(rad) {
  const deg = rad * RAD2DEG;
  const rounded = Math.abs(deg) < 0.05 ? 0 : deg;
  const sign = rounded > 0 ? '+' : '';
  return `${sign}${rounded.toFixed(1)}°`;
}

export function createTeleopPanel({
  badgeEl,
  cmdReadoutEl,
  padEl,
  stopBtn,
  kbToggleEl,
  linRangeEl,
  linValEl,
  angRangeEl,
  angValEl,
  modeButtons,
  sliders,
  targetLabels,
  actualLabels,
  presetsEl,
  resetSuspBtn,
  onNotice,
  onState,
}) {
  let maxVx = Number(linRangeEl?.value || 0.20);
  let maxWz = Number(angRangeEl?.value || 0.60);
  let kbEnabled = Boolean(kbToggleEl?.checked);
  let activePadKey = null;
  const pressedKeys = new Set();
  let driveTimer = null;
  let driveInFlight = false;
  let lastDriveActive = false;

  let suspMode = 'sync';
  const targetDeg = { rl: 0, rr: 0, bl: 0, br: 0 };
  let suspTimer = null;
  let suspDirty = false;
  let pollBusy = false;

  function updateSpeedLabels() {
    if (linValEl) linValEl.textContent = `${maxVx.toFixed(2)} m/s`;
    if (angValEl) angValEl.textContent = `${maxWz.toFixed(2)} rad/s`;
  }

  function currentVelocity() {
    if (activePadKey && PAD_DIRS[activePadKey]) {
      const [linSign, angSign] = PAD_DIRS[activePadKey];
      return { vx: linSign * maxVx, wz: angSign * maxWz };
    }
    if (kbEnabled && pressedKeys.size > 0) {
      let lin = 0;
      let ang = 0;
      if (pressedKeys.has('w') || pressedKeys.has('arrowup')) lin += 1;
      if (pressedKeys.has('s') || pressedKeys.has('arrowdown')) lin -= 1;
      if (pressedKeys.has('a') || pressedKeys.has('arrowleft')) ang += 1;
      if (pressedKeys.has('d') || pressedKeys.has('arrowright')) ang -= 1;
      return { vx: lin * maxVx, wz: ang * maxWz };
    }
    return { vx: 0, wz: 0 };
  }

  function setDriveBadge(active, vx = 0, wz = 0) {
    if (badgeEl) {
      badgeEl.textContent = active ? '手動走行中' : '待機';
      badgeEl.dataset.tone = active ? 'active' : 'idle';
    }
    if (cmdReadoutEl) {
      cmdReadoutEl.textContent = `vx ${vx >= 0 ? '+' : ''}${vx.toFixed(2)} / wz ${wz >= 0 ? '+' : ''}${wz.toFixed(2)}`;
    }
    if (active !== lastDriveActive) {
      lastDriveActive = active;
      onState?.({ active });
    }
  }

  async function sendDriveCommand(vx, wz) {
    if (driveInFlight) return;
    driveInFlight = true;
    try {
      await postJson('/api/teleop/cmd', { vx, wz }, 1500);
      setDriveBadge(Math.abs(vx) > 1e-4 || Math.abs(wz) > 1e-4, vx, wz);
    } catch (error) {
      onNotice?.(`手動操作エラー: ${error.message}`, 'error');
    } finally {
      driveInFlight = false;
    }
  }

  async function stopDrive() {
    activePadKey = null;
    pressedKeys.clear();
    if (driveTimer) {
      clearInterval(driveTimer);
      driveTimer = null;
    }
    padEl?.querySelectorAll('.pad-btn.is-pressed').forEach((b) => b.classList.remove('is-pressed'));
    setDriveBadge(false, 0, 0);
    try {
      await postJson('/api/teleop/stop', {}, 1500);
    } catch {
    }
  }

  function ensureDriveLoop() {
    const { vx, wz } = currentVelocity();
    if (Math.abs(vx) < 1e-4 && Math.abs(wz) < 1e-4) {
      stopDrive();
      return;
    }
    sendDriveCommand(vx, wz);
    if (!driveTimer) {
      driveTimer = setInterval(() => {
        const vel = currentVelocity();
        if (Math.abs(vel.vx) < 1e-4 && Math.abs(vel.wz) < 1e-4) {
          stopDrive();
          return;
        }
        sendDriveCommand(vel.vx, vel.wz);
      }, DRIVE_HEARTBEAT_MS);
    }
  }

  if (padEl) {
    padEl.querySelectorAll('[data-dir]').forEach((btn) => {
      const dir = btn.dataset.dir;
      const start = (event) => {
        if (event.button !== undefined && event.button !== 0) return;
        event.preventDefault();
        activePadKey = dir;
        btn.classList.add('is-pressed');
        btn.setPointerCapture?.(event.pointerId);
        ensureDriveLoop();
      };
      const end = () => {
        if (activePadKey === dir) {
          stopDrive();
        }
      };
      btn.addEventListener('pointerdown', start);
      btn.addEventListener('pointerup', end);
      btn.addEventListener('pointercancel', end);
    });
  }

  stopBtn?.addEventListener('click', () => {
    stopDrive();
  });

  linRangeEl?.addEventListener('input', () => {
    maxVx = Number(linRangeEl.value);
    updateSpeedLabels();
  });
  angRangeEl?.addEventListener('input', () => {
    maxWz = Number(angRangeEl.value);
    updateSpeedLabels();
  });

  kbToggleEl?.addEventListener('change', () => {
    kbEnabled = Boolean(kbToggleEl.checked);
    if (!kbEnabled && pressedKeys.size > 0) {
      stopDrive();
    }
  });

  const DRIVE_KEYS = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);
  window.addEventListener('keydown', (event) => {
    if (!kbEnabled) return;
    if (event.metaKey || event.ctrlKey || event.altKey || event.isComposing) return;
    if (document.querySelector('dialog[open]')) return;
    const target = event.target instanceof Element ? event.target : null;
    if (target?.closest('input, textarea, select, [contenteditable="true"]')) return;

    const key = event.key.toLowerCase();
    if (key === ' ') {
      event.preventDefault();
      stopDrive();
      return;
    }
    if (!DRIVE_KEYS.has(key)) return;
    event.preventDefault();
    if (!pressedKeys.has(key)) {
      pressedKeys.add(key);
      ensureDriveLoop();
    }
  });

  window.addEventListener('keyup', (event) => {
    const key = event.key.toLowerCase();
    if (!pressedKeys.has(key)) return;
    pressedKeys.delete(key);
    if (pressedKeys.size === 0 && !activePadKey) {
      stopDrive();
    } else {
      ensureDriveLoop();
    }
  });

  window.addEventListener('blur', () => {
    if (activePadKey || pressedKeys.size > 0) {
      stopDrive();
    }
  });

  // Suspension controls (rocker-bogie angles).
  function syncSliderDom() {
    for (const key of ['rl', 'rr', 'bl', 'br']) {
      if (sliders[key]) sliders[key].value = String(Math.round(targetDeg[key]));
      if (targetLabels[key]) targetLabels[key].textContent = fmtDeg(targetDeg[key] * DEG2RAD);
    }
    if (sliders.rr) sliders.rr.disabled = suspMode !== 'independent';
    if (sliders.br) sliders.br.disabled = suspMode === 'sync';
    Object.entries(modeButtons).forEach(([mode, btn]) => {
      if (!btn) return;
      const active = mode === suspMode;
      btn.classList.toggle('is-active', active);
      btn.setAttribute('aria-pressed', String(active));
    });
  }

  async function flushSuspension() {
    if (!suspDirty) return;
    suspDirty = false;
    try {
      await postJson(
        '/api/teleop/suspension',
        {
          rocker_left: targetDeg.rl * DEG2RAD,
          rocker_right: targetDeg.rr * DEG2RAD,
          bogie_left: targetDeg.bl * DEG2RAD,
          bogie_right: targetDeg.br * DEG2RAD,
          mode: suspMode,
        },
        2000,
      );
    } catch (error) {
      onNotice?.(`ロッカー・ボギー角度送信エラー: ${error.message}`, 'error');
    }
  }

  function scheduleSuspensionSend() {
    suspDirty = true;
    if (suspTimer) return;
    suspTimer = setTimeout(() => {
      suspTimer = null;
      flushSuspension();
    }, SUSP_THROTTLE_MS);
  }

  function setMode(mode) {
    suspMode = mode;
    if (mode === 'sync') {
      targetDeg.rr = targetDeg.rl;
      targetDeg.br = targetDeg.bl;
    } else if (mode === 'differential') {
      targetDeg.rr = -targetDeg.rl;
    }
    syncSliderDom();
    scheduleSuspensionSend();
  }

  Object.entries(modeButtons).forEach(([mode, btn]) => {
    btn?.addEventListener('click', () => setMode(mode));
  });

  sliders.rl?.addEventListener('input', () => {
    const val = Number(sliders.rl.value);
    targetDeg.rl = val;
    if (suspMode === 'sync') targetDeg.rr = val;
    else if (suspMode === 'differential') targetDeg.rr = -val;
    syncSliderDom();
    scheduleSuspensionSend();
  });

  sliders.rr?.addEventListener('input', () => {
    targetDeg.rr = Number(sliders.rr.value);
    syncSliderDom();
    scheduleSuspensionSend();
  });

  sliders.bl?.addEventListener('input', () => {
    const val = Number(sliders.bl.value);
    targetDeg.bl = val;
    if (suspMode === 'sync') targetDeg.br = val;
    syncSliderDom();
    scheduleSuspensionSend();
  });

  sliders.br?.addEventListener('input', () => {
    targetDeg.br = Number(sliders.br.value);
    syncSliderDom();
    scheduleSuspensionSend();
  });

  presetsEl?.querySelectorAll('[data-preset]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const p = PRESETS[btn.dataset.preset];
      if (!p) return;
      suspMode = p.mode;
      targetDeg.rl = p.rl;
      targetDeg.rr = p.rr;
      targetDeg.bl = p.bl;
      targetDeg.br = p.br;
      syncSliderDom();
      suspDirty = true;
      flushSuspension();
      onNotice?.(`サスペンション姿勢: ${p.label}`, 'info');
    });
  });

  resetSuspBtn?.addEventListener('click', async () => {
    targetDeg.rl = 0;
    targetDeg.rr = 0;
    targetDeg.bl = 0;
    targetDeg.br = 0;
    syncSliderDom();
    try {
      await postJson('/api/teleop/suspension/reset', {}, 2000);
      onNotice?.('ロッカー・ボギー角度を 0° にリセットしました', 'info');
    } catch (error) {
      onNotice?.(`リセットエラー: ${error.message}`, 'error');
    }
  });

  async function poll() {
    if (pollBusy) return;
    pollBusy = true;
    try {
      const status = await getJson('/api/teleop/status', 2000);
      if (!status?.available) return;
      const actual = status.suspension?.actual;
      const hasFb = Boolean(status.suspension?.has_feedback);
      if (actual) {
        const map = {
          rl: actual.rocker_left,
          rr: actual.rocker_right,
          bl: actual.bogie_left,
          br: actual.bogie_right,
        };
        for (const [k, rad] of Object.entries(map)) {
          if (actualLabels[k]) {
            actualLabels[k].textContent = hasFb ? `実測 ${fmtDeg(rad)}` : '実測 —';
          }
        }
      }
      if (!activePadKey && pressedKeys.size === 0) {
        setDriveBadge(Boolean(status.active), status.cmd?.vx || 0, status.cmd?.wz || 0);
      }
    } catch {
    } finally {
      pollBusy = false;
    }
  }

  updateSpeedLabels();
  syncSliderDom();

  return {
    poll,
    stopDrive,
    isKeyboardDriveActive: () => kbEnabled,
  };
}
