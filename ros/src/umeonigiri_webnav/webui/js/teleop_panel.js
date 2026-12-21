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
  if (!Number.isFinite(rad)) return '—';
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
  gamepadToggleEl,
  gamepadBadgeEl,
  gamepadNameEl,
  gamepadAxisLyEl,
  gamepadAxisRxEl,
  gamepadAxisLyValEl,
  gamepadAxisRxValEl,
  isActiveTab,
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
  let driveSeq = 0;
  let driveAbortController = null;
  let lastDriveActive = false;

  let suspMode = 'sync';
  const targetDeg = { rl: 0, rr: 0, bl: 0, br: 0 };
  let suspTimer = null;
  let suspDirty = false;
  let suspInFlight = false;
  let suspSeq = 0;
  let suspUserEdited = false;
  let suspSynced = false;
  let pollBusy = false;

  let gamepadArmed = false;
  let gamepadConnected = false;
  let gamepadInitialized = false;
  let gamepadTogglePending = false;
  let gamepadSeq = 0;
  let gamepadHeartbeatAt = 0;
  let lastEmittedActive = false;

  function emitTeleopState() {
    const active = lastDriveActive || gamepadArmed;
    if (active !== lastEmittedActive) {
      lastEmittedActive = active;
      onState?.({ active });
    }
  }
  let gamepadLimitsKey = '';

  function updateSpeedLabels() {
    if (linValEl) linValEl.textContent = `${maxVx.toFixed(2)} m/s`;
    if (angValEl) angValEl.textContent = `${maxWz.toFixed(2)} rad/s`;
  }

  function currentVelocity() {
    if (activePadKey && PAD_DIRS[activePadKey]) {
      const [linSign, angSign] = PAD_DIRS[activePadKey];
      return { vx: linSign * maxVx, wz: angSign * maxWz };
    }
    if (isKeyboardDriveActive() && pressedKeys.size > 0) {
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
      emitTeleopState();
    }
  }

  let consecutiveDriveErrors = 0;

  async function sendDriveCommand(vx, wz) {
    if (driveInFlight) return;
    const seq = driveSeq;
    driveInFlight = true;
    const controller = new AbortController();
    driveAbortController = controller;
    setDriveBadge(Math.abs(vx) > 1e-4 || Math.abs(wz) > 1e-4, vx, wz);
    try {
      await postJson('/api/teleop/cmd', { vx, wz }, 1500, controller.signal);
      consecutiveDriveErrors = 0;
      if (seq === driveSeq) {
        setDriveBadge(Math.abs(vx) > 1e-4 || Math.abs(wz) > 1e-4, vx, wz);
      }
    } catch (error) {
      if (!controller.signal.aborted && seq === driveSeq) {
        consecutiveDriveErrors += 1;
        onNotice?.(`手動操作エラー: ${error.message}`, 'error');
        if (consecutiveDriveErrors >= 3) {
          stopDrive({ sendRequest: false });
        }
      }
    } finally {
      if (driveAbortController === controller) {
        driveAbortController = null;
      }
      driveInFlight = false;
      // If stopDrive() was called while this cmd was in flight, ensure server stops.
      if (seq !== driveSeq && !activePadKey && pressedKeys.size === 0) {
        postJson('/api/teleop/stop', {}, 1500).catch(() => {});
      }
    }
  }

  async function stopDrive({ sendRequest = true } = {}) {
    // Cancel local drive state and heartbeat timer synchronously before any network await.
    driveSeq += 1;
    const wasInFlight = driveInFlight;
    const wasActive = lastDriveActive;
    const hadDriveActivity =
      wasInFlight || wasActive || activePadKey !== null || pressedKeys.size > 0 || driveTimer !== null;
    if (driveAbortController) {
      driveAbortController.abort();
      driveAbortController = null;
    }
    activePadKey = null;
    pressedKeys.clear();
    if (driveTimer) {
      clearInterval(driveTimer);
      driveTimer = null;
    }
    padEl?.querySelectorAll('.pad-btn.is-pressed').forEach((b) => b.classList.remove('is-pressed'));
    setDriveBadge(false, 0, 0);

    const tasks = [];
    if (gamepadArmed || gamepadTogglePending) {
      tasks.push(disableGamepad({ sendRequest }));
    }
    if (sendRequest && hadDriveActivity) {
      tasks.push(
        postJson('/api/teleop/stop', {}, 1500).catch((error) => {
          if (wasInFlight || wasActive) {
            onNotice?.(`手動停止エラー: ${error.message}`, 'error');
          }
        }),
      );
    }
    if (tasks.length > 0) {
      await Promise.allSettled(tasks);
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
        padEl.querySelectorAll('.pad-btn.is-pressed').forEach((b) => b.classList.remove('is-pressed'));
        activePadKey = dir;
        btn.classList.add('is-pressed');
        try {
          btn.setPointerCapture?.(event.pointerId);
        } catch {
        }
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
      btn.addEventListener('lostpointercapture', end);
    });
  }

  stopBtn?.addEventListener('click', () => {
    stopDrive();
  });

  linRangeEl?.addEventListener('input', () => {
    maxVx = Number(linRangeEl.value);
    updateSpeedLabels();
  });
  linRangeEl?.addEventListener('change', () => linRangeEl.blur());
  angRangeEl?.addEventListener('input', () => {
    maxWz = Number(angRangeEl.value);
    updateSpeedLabels();
  });
  angRangeEl?.addEventListener('change', () => angRangeEl.blur());

  kbToggleEl?.addEventListener('change', () => {
    kbEnabled = Boolean(kbToggleEl.checked);
    if (kbEnabled) {
      kbToggleEl.blur();
    } else if (pressedKeys.size > 0) {
      stopDrive();
    }
  });

  const DRIVE_KEYS = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);
  const TEXT_INPUT_SELECTOR =
    'input:not([type="checkbox"]):not([type="radio"]):not([type="button"]):not([type="range"]), textarea, select, [contenteditable="true"]';
  function isKeyboardDriveActive() {
    return kbEnabled && (typeof isActiveTab !== 'function' || isActiveTab());
  }

  window.addEventListener('keydown', (event) => {
    if (event.metaKey || event.ctrlKey || event.altKey || event.isComposing) return;
    const target = event.target instanceof Element ? event.target : null;
    const isTextInput = Boolean(target?.closest(TEXT_INPUT_SELECTOR));
    const key = event.key.toLowerCase();

    // Spacebar emergency stop must remain reachable even if a modal dialog opened mid-drive.
    if (key === ' ') {
      const hasDrive = activePadKey !== null || pressedKeys.size > 0 || lastDriveActive ||
        gamepadArmed || gamepadTogglePending;
      if (hasDrive || (!document.querySelector('dialog[open]') && isKeyboardDriveActive() && !isTextInput)) {
        event.preventDefault();
        stopDrive();
      }
      return;
    }
    if (document.querySelector('dialog[open]')) return;
    if (!isKeyboardDriveActive()) return;
    if (isTextInput) return;
    if (!DRIVE_KEYS.has(key)) return;
    if (target?.matches('input[type="range"]') && key.startsWith('arrow')) return;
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
    if (activePadKey || pressedKeys.size > 0 || gamepadArmed || gamepadTogglePending) {
      stopDrive();
    }
  });

  document.addEventListener('visibilitychange', () => {
    if (document.hidden &&
        (activePadKey || pressedKeys.size > 0 || gamepadArmed || gamepadTogglePending)) {
      stopDrive();
    }
  });

  window.addEventListener('pagehide', () => {
    const wasGamepadArmed = gamepadArmed || gamepadTogglePending;
    if (!activePadKey && pressedKeys.size === 0 && !lastDriveActive && !wasGamepadArmed) return;
    stopDrive({ sendRequest: false }).catch(() => {});
    try {
      if (typeof navigator.sendBeacon === 'function') {
        navigator.sendBeacon('/api/teleop/stop', new Blob(['{}'], { type: 'application/json' }));
        if (wasGamepadArmed) {
          navigator.sendBeacon('/api/teleop/gamepad/enable',
            new Blob(['{"enabled":false}'], { type: 'application/json' }));
        }
      } else {
        fetch('/api/teleop/stop', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: '{}',
          keepalive: true,
        }).catch(() => {});
        if (wasGamepadArmed) {
          fetch('/api/teleop/gamepad/enable', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: '{"enabled":false}',
            keepalive: true,
          }).catch(() => {});
        }
      }
    } catch {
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

  let suspAbortController = null;

  async function flushSuspension() {
    if (suspInFlight || !suspDirty) return;
    const seq = suspSeq;
    suspInFlight = true;
    suspDirty = false;
    const controller = new AbortController();
    suspAbortController = controller;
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
        controller.signal,
      );
    } catch (error) {
      if (!controller.signal.aborted && seq === suspSeq) {
        onNotice?.(`ロッカー・ボギー角度送信エラー: ${error.message}`, 'error');
      }
    } finally {
      if (suspAbortController === controller) {
        suspAbortController = null;
      }
      suspInFlight = false;
      if (suspDirty && seq === suspSeq) flushSuspension();
    }
  }

  function scheduleSuspensionSend() {
    suspUserEdited = true;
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

  Object.values(sliders).forEach((slider) => {
    slider?.addEventListener('change', () => slider.blur());
  });

  presetsEl?.querySelectorAll('[data-preset]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const p = PRESETS[btn.dataset.preset];
      if (!p) return;
      suspUserEdited = true;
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
    suspSeq += 1;
    if (suspAbortController) {
      suspAbortController.abort();
      suspAbortController = null;
    }
    if (suspTimer) {
      clearTimeout(suspTimer);
      suspTimer = null;
    }
    suspUserEdited = true;
    suspDirty = false;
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

  function setGamepadBadge(text, tone) {
    if (!gamepadBadgeEl) return;
    gamepadBadgeEl.textContent = text;
    gamepadBadgeEl.dataset.tone = tone;
  }

  function setGamepadAxis(el, valueEl, normalized, active) {
    const clamped = Math.max(-1, Math.min(1, normalized));
    if (el) {
      el.style.left = `${50 + clamped * 50}%`;
      el.dataset.active = active ? 'true' : 'false';
    }
    if (valueEl) {
      const sign = clamped >= 0 ? '+' : '';
      valueEl.textContent = `${sign}${clamped.toFixed(2)}`;
    }
  }

  async function pushGamepadLimits() {
    const key = `${maxVx.toFixed(3)}:${maxWz.toFixed(3)}`;
    if (key === gamepadLimitsKey) return;
    gamepadLimitsKey = key;
    try {
      await postJson('/api/teleop/gamepad/limits', { max_vx: maxVx, max_wz: maxWz }, 2000);
    } catch {
      gamepadLimitsKey = '';
    }
  }

  async function disableGamepad({ announce = false, sendRequest = true } = {}) {
    // Bump the sequence even for an in-flight enable so its completion cannot arm the pad after
    // an emergency stop/blur/pagehide, and clear its pending flag so the toggle cannot stay stuck.
    const shouldDisable = gamepadArmed || gamepadTogglePending;
    gamepadSeq += 1;
    gamepadArmed = false;
    gamepadTogglePending = false;
    emitTeleopState();
    if (gamepadToggleEl) {
      gamepadToggleEl.checked = false;
      gamepadToggleEl.disabled = !gamepadConnected;
    }
    if (!shouldDisable || !sendRequest) return;
    try {
      await postJson('/api/teleop/gamepad/enable', { enabled: false }, 1500);
    } catch {
    }
    if (announce) onNotice?.('コントローラ入力を無効化しました', 'info');
  }

  async function pollGamepad() {
    const seq = gamepadSeq;
    let status;
    try {
      status = await getJson('/api/teleop/gamepad', 2000);
    } catch {
      return;
    }
    if (seq !== gamepadSeq) return;
    const available = Boolean(status?.available);
    gamepadConnected = Boolean(status?.connected);
    if (!gamepadInitialized) {
      gamepadInitialized = true;
      if (status?.enabled) {
        // Another session left the pad armed; fail closed until this UI arms it.
        postJson('/api/teleop/gamepad/enable', { enabled: false }, 1500).catch(() => {});
      }
    }
    if (gamepadArmed && (!available || !gamepadConnected || !status?.enabled)) {
      gamepadArmed = false;
      emitTeleopState();
      onNotice?.('コントローラ入力を自動停止しました（接続または通信が途切れました）', 'warn');
    }
    if (gamepadToggleEl) {
      gamepadToggleEl.disabled = !gamepadConnected || gamepadTogglePending;
      if (!gamepadTogglePending) gamepadToggleEl.checked = gamepadArmed;
    }
    if (!gamepadConnected) gamepadLimitsKey = '';
    if (gamepadConnected) {
      await pushGamepadLimits();
      if (seq !== gamepadSeq) return;
    }

    const mapping = status?.mapping || {};
    if (gamepadNameEl) {
      const name = status?.name || status?.device || '—';
      gamepadNameEl.textContent = name;
      gamepadNameEl.title = status?.error ? `${name} (${status.error})` : name;
    }
    const axes = Array.isArray(status?.axes) ? status.axes : [];
    const axisValue = (index) => {
      const raw = (axes[index] || 0) / 32767;
      return Math.abs(raw) < 0.02 ? 0 : raw;
    };
    const ly = axisValue(mapping.axis_linear ?? 1);
    const rx = axisValue(mapping.axis_angular ?? 3);
    setGamepadAxis(gamepadAxisLyEl, gamepadAxisLyValEl, -ly, gamepadArmed);
    setGamepadAxis(gamepadAxisRxEl, gamepadAxisRxValEl, rx, gamepadArmed);
    if (!available) {
      setGamepadBadge('未接続', 'idle');
    } else if (!gamepadConnected) {
      setGamepadBadge('切断', 'bad');
    } else if (status?.stop) {
      setGamepadBadge('停止中', 'warn');
    } else if (status?.enabled) {
      setGamepadBadge('有効', 'active');
    } else {
      setGamepadBadge('待機', 'idle');
    }
    if (gamepadArmed && Date.now() - gamepadHeartbeatAt >= 500) {
      gamepadHeartbeatAt = Date.now();
      postJson('/api/teleop/gamepad/heartbeat', {}, 1500).catch(() => {});
    }
  }

  gamepadToggleEl?.addEventListener('change', async () => {
    const seq = ++gamepadSeq;
    const want = Boolean(gamepadToggleEl.checked);
    gamepadTogglePending = true;
    gamepadToggleEl.disabled = true;
    try {
      await postJson('/api/teleop/gamepad/enable', { enabled: want }, 2000);
      if (seq !== gamepadSeq) {
        if (want) {
          postJson('/api/teleop/gamepad/enable', { enabled: false }, 1500).catch(() => {});
        }
        return;
      }
      gamepadArmed = want;
      emitTeleopState();
      gamepadHeartbeatAt = Date.now();
      gamepadLimitsKey = '';
      onNotice?.(want ? 'コントローラ入力を有効化しました' : 'コントローラ入力を無効化しました',
        'info');
    } catch (error) {
      if (seq !== gamepadSeq) return;
      gamepadToggleEl.checked = !want;
      gamepadArmed = false;
      emitTeleopState();
      onNotice?.(`コントローラ切替エラー: ${error.message}`, 'error');
    } finally {
      if (seq === gamepadSeq) {
        gamepadTogglePending = false;
        gamepadToggleEl.disabled = !gamepadConnected;
      }
    }
  });

  async function poll() {
    if (pollBusy) return;
    pollBusy = true;
    const gamepadPoll = pollGamepad();
    try {
      const status = await getJson('/api/teleop/status', 2000);
      if (!status?.available) return;
      if (!suspSynced && !suspUserEdited && status.suspension) {
        suspSynced = true;
        const t = status.suspension.target;
        if (typeof status.suspension.mode === 'string' && modeButtons[status.suspension.mode]) {
          suspMode = status.suspension.mode;
        }
        if (t) {
          if (Number.isFinite(t.rocker_left)) targetDeg.rl = Math.round(t.rocker_left * RAD2DEG);
          if (Number.isFinite(t.rocker_right)) targetDeg.rr = Math.round(t.rocker_right * RAD2DEG);
          if (Number.isFinite(t.bogie_left)) targetDeg.bl = Math.round(t.bogie_left * RAD2DEG);
          if (Number.isFinite(t.bogie_right)) targetDeg.br = Math.round(t.bogie_right * RAD2DEG);
        }
        syncSliderDom();
      }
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
      await gamepadPoll;
      pollBusy = false;
    }
  }

  updateSpeedLabels();
  syncSliderDom();

  return {
    poll,
    stopDrive,
    isKeyboardDriveActive,
  };
}
