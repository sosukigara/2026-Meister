// SPDX-License-Identifier: MIT
'use strict';

import { getJson, postJson } from './api.js';
import {
  clampGripper,
  clampToWorkspace,
  forwardKinematics,
  insideWorkspace,
  solvePositionIkFixedJ4,
} from './arm_kinematics.js';
import { createArmView } from './arm_view3d.js';

const DEG = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;

function validGeometry(g) {
  if (!g || typeof g !== 'object') return false;
  if (![g.z0, g.l1, g.l2, g.l3].every(Number.isFinite)) return false;
  if (!Array.isArray(g.limits) || g.limits.length < 4) return false;
  return g.limits.slice(0, 4).every((pair) => Array.isArray(pair) && pair.length >= 2
    && Number.isFinite(pair[0]) && Number.isFinite(pair[1]));
}

function finiteVec3(value) {
  return Array.isArray(value) && value.length >= 3 && value.slice(0, 3).every(Number.isFinite);
}

function setRangeValue(input, value) {
  if (!input || !Number.isFinite(value)) return;
  const min = Number(input.min);
  const max = Number(input.max);
  const clamped = Number.isFinite(min) && Number.isFinite(max)
    ? Math.min(max, Math.max(min, value))
    : value;
  input.value = String(clamped);
}

export function createArmManual({
  panelEl,
  badgeEl,
  msgEl,
  canvasEl,
  expandBtn,
  enableEl,
  targetXyzEl,
  tcpXyzEl,
  jointsEl,
  gripperEl,
  j4Input,
  j4ValEl,
  gripInput,
  gripValEl,
  speedInput,
  speedValEl,
  openBtn,
  closeBtn,
  viewResetBtn,
  applyBtn,
  stopBtn,
  estopBtn,
  isActiveTab,
  onNotice,
  onEstop,
}) {
  let geometry = null;
  let geometryKey = '';
  let status = null;
  let enabled = false;
  let target = null;
  let j4 = 0;
  let gripper = 0;
  let speed = 0.3;
  let dirty = false;
  let previewJoints = null;
  let previewValid = true;
  let previewError = '';
  let inFlight = false;
  let stopping = false;
  let pollBusy = false;
  let pollSeq = 0;
  let lastPollAt = 0;
  let wasMoving = false;
  let lastApplyError = '';
  let j4Range = { minDeg: -148.5, maxDeg: 148.5 };
  let fullscreen = false;

  function setFullscreen(next) {
    const active = Boolean(next && panelEl);
    fullscreen = active;
    if (panelEl) panelEl.classList.toggle('is-fullscreen', active);
    document.body.classList.toggle('arm-manual-fullscreen', active);
    if (expandBtn) {
      expandBtn.setAttribute('aria-pressed', String(active));
      expandBtn.textContent = active ? '元に戻す' : '全面表示';
      expandBtn.title = active ? 'アーム手動操作を元に戻す (Esc)' : 'アーム手動操作を全面表示';
      expandBtn.setAttribute('aria-label', active ? 'アーム手動操作を元に戻す' : 'アーム手動操作を全面表示');
    }
    requestAnimationFrame(() => view.resize?.());
  }

  function onKeyDown(event) {
    if (fullscreen && event.key === 'Escape') {
      event.preventDefault();
      setFullscreen(false);
    }
  }

  const view = createArmView({
    canvas: canvasEl,
    onTargetChange(next) {
      if (!canEdit()) return;
      target = clampToWorkspace(geometry, next);
      dirty = true;
      lastApplyError = '';
      recomputePreview();
      render();
    },
  });

  function motionLocked() {
    return Boolean(status?.moving || inFlight || stopping);
  }

  function gateReady() {
    return Boolean(status?.available && status.gate_ok && status.feedback_ok
      && status.telemetry_ok && !status.estop && !status.auto_busy);
  }

  function canEdit() {
    return Boolean(geometry && enabled && gateReady() && !motionLocked());
  }

  function recomputePreview() {
    if (!geometry || !target) {
      previewJoints = null;
      previewValid = false;
      previewError = !geometry ? 'アーム幾何情報を待っています' : '目標位置がありません';
      return;
    }
    if (!insideWorkspace(geometry, target)) {
      previewJoints = null;
      previewValid = false;
      previewError = '目標位置がワークスペース外です';
      return;
    }
    const reference = status?.feedback_ok && Array.isArray(status.joints_rad)
      ? status.joints_rad
      : [0, 0.4, 0.4, j4];
    const solved = solvePositionIkFixedJ4(geometry, target, j4, reference);
    if (!solved) {
      previewJoints = null;
      previewValid = false;
      previewError = '到達不能（関節限界）— 位置または J4 を調整してください';
      return;
    }
    previewJoints = solved;
    previewValid = true;
    previewError = '';
  }

  function configureGeometry(nextGeometry) {
    geometry = nextGeometry;
    const loDeg = nextGeometry.limits[3][0] * RAD_TO_DEG;
    const hiDeg = nextGeometry.limits[3][1] * RAD_TO_DEG;
    j4Range = {
      minDeg: Math.ceil(loDeg * 2) / 2,
      maxDeg: Math.floor(hiDeg * 2) / 2,
    };
    j4Input.min = String(j4Range.minDeg);
    j4Input.max = String(j4Range.maxDeg);
    j4Input.step = '0.5';
    const gripMaxMm = Math.max(0, clampGripper(nextGeometry, 1) * 1000);
    const gripMinMm = Math.max(0, clampGripper(nextGeometry, 0) * 1000);
    gripInput.min = String(gripMinMm);
    gripInput.max = String(gripMaxMm);
    gripInput.step = '1';
    view.setGeometry(nextGeometry);
  }

  function syncTargetFromStatus(nextStatus) {
    if (!geometry || !nextStatus?.feedback_ok) return;
    let tcp = finiteVec3(nextStatus.tcp_m) ? nextStatus.tcp_m.slice(0, 3) : null;
    if (!tcp && Array.isArray(nextStatus.joints_rad) && nextStatus.joints_rad.length >= 4) {
      const fk = forwardKinematics(geometry, nextStatus.joints_rad);
      tcp = [fk.x, fk.y, fk.z];
    }
    if (tcp) target = clampToWorkspace(geometry, tcp);
    if (Array.isArray(nextStatus.joints_rad) && nextStatus.joints_rad.length >= 4
      && nextStatus.joints_rad.slice(0, 4).every(Number.isFinite)) {
      const j4Deg = nextStatus.joints_rad[3] * RAD_TO_DEG;
      j4 = Math.min(j4Range.maxDeg, Math.max(j4Range.minDeg, j4Deg)) * DEG;
      setRangeValue(j4Input, j4 * RAD_TO_DEG);
    }
    if (Number.isFinite(nextStatus.gripper_m)) {
      gripper = clampGripper(geometry, nextStatus.gripper_m);
      setRangeValue(gripInput, gripper * 1000);
    }
  }

  function applyStatus(nextStatus, { fromApply = false } = {}) {
    if (!nextStatus || typeof nextStatus !== 'object') return;
    status = nextStatus;
    if (validGeometry(nextStatus.geometry)) {
      const key = JSON.stringify([
        nextStatus.geometry.z0, nextStatus.geometry.l1, nextStatus.geometry.l2, nextStatus.geometry.l3,
        nextStatus.geometry.limits, nextStatus.geometry.gripper_min_m, nextStatus.geometry.gripper_max_m,
      ]);
      if (key !== geometryKey) {
        geometryKey = key;
        configureGeometry(nextStatus.geometry);
        if (target) target = clampToWorkspace(geometry, target);
      }
    }
    if (nextStatus.feedback_ok && Array.isArray(nextStatus.joints_rad)
      && nextStatus.joints_rad.length >= 4 && nextStatus.joints_rad.slice(0, 4).every(Number.isFinite)) {
      view.updateMeasured(nextStatus.joints_rad, nextStatus.gripper_m);
    }
    const unsafe = !nextStatus.available || nextStatus.estop || nextStatus.auto_busy
      || !nextStatus.gate_ok;
    if (unsafe && enabled) {
      enabled = false;
      dirty = false;
    }
    const moving = Boolean(nextStatus.moving);
    if (wasMoving && !moving) {
      dirty = false;
      lastApplyError = '';
    }
    wasMoving = moving;
    if (!fromApply && !dirty && nextStatus.feedback_ok) {
      syncTargetFromStatus(nextStatus);
    }
    if (!target && geometry && nextStatus.feedback_ok) {
      syncTargetFromStatus(nextStatus);
    }
    if (geometry && target) recomputePreview();
    render();
  }

  function syncSpeedFromInput() {
    const percent = Number(speedInput.value);
    if (Number.isFinite(percent)) speed = Math.min(1, Math.max(0.05, percent / 100));
  }

  async function poll(force = false) {
    if (pollBusy) return;
    const now = Date.now();
    if (!force && isActiveTab && !isActiveTab() && now - lastPollAt < 1000) return;
    pollBusy = true;
    lastPollAt = now;
    const seq = ++pollSeq;
    try {
      const next = await getJson('/api/arm/manual/status', 1500);
      if (seq === pollSeq) applyStatus(next);
    } catch {
      // Offline banner is handled by api.js.
    } finally {
      pollBusy = false;
    }
  }

  async function refreshSoon() {
    lastPollAt = 0;
    await poll(true);
  }

  function syncSlidersFromState() {
    setRangeValue(j4Input, j4 * RAD_TO_DEG);
    setRangeValue(gripInput, gripper * 1000);
    if (speedValEl) speedValEl.textContent = `${Math.round(speed * 100)}%`;
    if (j4ValEl) j4ValEl.textContent = `${(j4 * RAD_TO_DEG).toFixed(1)}°`;
    if (gripValEl) gripValEl.textContent = `${Math.round(gripper * 1000)} mm`;
  }

  function render() {
    const available = Boolean(status?.available);
    const editable = canEdit();
    const locked = motionLocked();
    if (enableEl) {
      enableEl.setAttribute('aria-checked', String(enabled));
      enableEl.disabled = !available;
    }
    if (j4Input) j4Input.disabled = !editable;
    if (gripInput) gripInput.disabled = !editable;
    if (speedInput) speedInput.disabled = !available || locked;
    if (openBtn) openBtn.disabled = !editable;
    if (closeBtn) closeBtn.disabled = !editable;
    if (viewResetBtn) viewResetBtn.disabled = false;
    if (applyBtn) applyBtn.disabled = !(editable && previewValid && dirty) || inFlight || stopping;
    if (stopBtn) stopBtn.disabled = !available || (!status.moving && !inFlight && !stopping);
    if (estopBtn) {
      const engaged = Boolean(status?.estop);
      estopBtn.disabled = engaged;
      estopBtn.textContent = engaged ? 'E-STOP 中' : '非常停止';
      estopBtn.setAttribute('aria-pressed', String(engaged));
    }
    syncSlidersFromState();

    let badge = '手動: 待機';
    let tone = 'idle';
    let message = '状態を取得中…';
    let msgTone = 'idle';
    if (!status) {
      // Initial state before first poll.
    } else if (!available) {
      badge = '手動: 未接続';
      message = '手動アーム制御に接続されていません';
      msgTone = 'bad';
    } else if (status.estop) {
      badge = 'E-STOP 中';
      tone = 'bad';
      message = 'E-STOP 中は手動操作できません（解除後に再度有効化してください）';
      msgTone = 'bad';
    } else if (!status.gate_ok) {
      badge = '手動: 無効';
      tone = 'warn';
      if (status.geometry_verified === false && status.gate_age_s >= 0) {
        message = 'geometry_verified=false のため手動アーム操作は無効です';
      } else {
        message = '自動把持ノードの安全ゲートを待っています';
      }
      msgTone = 'warn';
    } else if (!status.feedback_ok) {
      badge = 'フィードバック待ち';
      tone = 'warn';
      message = '関節フィードバック（/joint_states）を待っています';
      msgTone = 'warn';
    } else if (!status.telemetry_ok) {
      badge = '自動把持状態待ち';
      tone = 'warn';
      message = '自動把持ノードのテレメトリを待っています';
      msgTone = 'warn';
    } else if (status.auto_busy) {
      badge = '自動把持中';
      tone = 'active';
      message = '自動把持の実行中は手動操作できません';
      msgTone = 'warn';
    } else if (locked) {
      badge = stopping ? '停止中' : '移動中';
      tone = 'active';
      message = stopping ? '手動停止を要求しています…' : '動作完了まで操作をロックしています';
      msgTone = 'active';
    } else if (lastApplyError) {
      badge = '手動: エラー';
      tone = 'bad';
      message = lastApplyError;
      msgTone = 'bad';
    } else if (!enabled) {
      badge = '手動: 待機';
      message = '「操作有効」をオンにして、3D の目標ハンドルをドラッグしてください';
    } else if (!geometry || !target) {
      badge = '手動: 準備中';
      message = 'アーム幾何情報とフィードバックを待っています';
      msgTone = 'warn';
    } else if (!previewValid) {
      badge = '到達不能';
      tone = 'bad';
      message = previewError;
      msgTone = 'bad';
    } else if (status.last_error) {
      badge = '手動: 確認';
      tone = 'warn';
      message = status.last_error;
      msgTone = 'warn';
    } else if (dirty) {
      badge = '手動: 適用待ち';
      tone = 'warn';
      message = 'ゴースト目標を確認して「手動 適用」を押してください';
      msgTone = 'warn';
    } else {
      badge = '手動: 準備完了';
      tone = 'ok';
      message = '目標をドラッグし、「手動 適用」で滑らかに移動します';
      msgTone = 'ok';
    }
    if (badgeEl) {
      badgeEl.textContent = badge;
      badgeEl.dataset.tone = tone;
    }
    if (msgEl) {
      msgEl.textContent = message;
      msgEl.dataset.tone = msgTone;
    }

    if (targetXyzEl) {
      targetXyzEl.textContent = target
        ? target.map((v) => v.toFixed(3)).join(', ') + ' m'
        : '—';
    }
    const feedbackOk = Boolean(status?.feedback_ok);
    if (tcpXyzEl) {
      const tcp = feedbackOk && finiteVec3(status.tcp_m) ? status.tcp_m : null;
      tcpXyzEl.textContent = tcp ? tcp.slice(0, 3).map((v) => v.toFixed(3)).join(', ') + ' m' : '—';
    }
    if (jointsEl) {
      const joints = feedbackOk && Array.isArray(status.joints_rad)
        && status.joints_rad.length >= 4 && status.joints_rad.slice(0, 4).every(Number.isFinite)
        ? status.joints_rad : null;
      jointsEl.textContent = joints
        ? joints.slice(0, 4).map((v) => (v * RAD_TO_DEG).toFixed(1) + '°').join(' / ')
        : '—';
    }
    if (gripperEl) {
      gripperEl.textContent = feedbackOk && Number.isFinite(status.gripper_m)
        ? `${(status.gripper_m * 1000).toFixed(0)} / ${(gripper * 1000).toFixed(0)} mm`
        : '—';
    }

    view.setInteractive(editable);
    if (geometry && target) {
      view.updateTarget({
        target,
        previewJoints,
        gripper,
        valid: previewValid,
        showGhost: Boolean(enabled && dirty && previewValid),
      });
    } else if (canvasEl) {
      view.updateTarget({ target: null, previewJoints: null, gripper, valid: false, showGhost: false });
    }
  }

  function markEdited() {
    lastApplyError = '';
    dirty = true;
    recomputePreview();
    render();
  }

  async function toggleEnable() {
    if (!status?.available) return;
    if (!enabled) {
      if (motionLocked()) return;
      if (!gateReady()) {
        lastApplyError = '';
        enabled = true;
        render();
        return;
      }
      enabled = true;
      lastApplyError = '';
      // Start from current measured pose whenever arming.
      if (!dirty) syncTargetFromStatus(status);
      recomputePreview();
      render();
      return;
    }
    enabled = false;
    dirty = false;
    lastApplyError = '';
    const shouldStop = Boolean(status?.moving || inFlight);
    if (status?.feedback_ok) syncTargetFromStatus(status);
    recomputePreview();
    render();
    if (shouldStop) await stopMotion();
  }

  async function apply() {
    if (!canEdit() || !previewValid || !dirty || inFlight) return;
    inFlight = true;
    lastApplyError = '';
    render();
    const payload = {
      x: target[0],
      y: target[1],
      z: target[2],
      j4,
      gripper,
      speed,
    };
    let accepted = false;
    try {
      const result = await postJson('/api/arm/manual/apply', payload, 5000);
      accepted = true;
      onNotice?.('手動アーム指令を送信しました', 'ok');
      if (result?.manual) applyStatus(result.manual, { fromApply: true });
    } catch (error) {
      lastApplyError = error?.message || '手動アーム指令に失敗しました';
      onNotice?.(`手動アーム指令に失敗: ${lastApplyError}`, 'error');
    } finally {
      inFlight = false;
      if (accepted && status && !status.moving) {
        dirty = false;
        if (status.feedback_ok) syncTargetFromStatus(status);
        recomputePreview();
      }
      render();
    }
  }

  async function stopMotion() {
    if (stopping) return;
    stopping = true;
    render();
    try {
      const result = await postJson('/api/arm/manual/stop', {}, 2500);
      lastApplyError = '';
      onNotice?.('手動アーム停止を要求しました', 'warn');
      dirty = false;
      if (result?.manual) {
        applyStatus(result.manual);
        if (result.manual.feedback_ok) {
          syncTargetFromStatus(result.manual);
          recomputePreview();
        }
      }
    } catch (error) {
      lastApplyError = error?.message || '手動アームを停止できません';
      onNotice?.(`手動アームを停止できません: ${lastApplyError}`, 'error');
    } finally {
      stopping = false;
      render();
    }
  }

  async function engageEstop() {
    if (status?.estop) return;
    enabled = false;
    dirty = false;
    lastApplyError = '';
    render();
    if (onEstop) {
      try {
        await onEstop(true);
      } catch {
        // Top-level E-STOP handler logs failures.
      }
    } else {
      try {
        await postJson('/api/estop', { engage: true }, 4000);
      } catch (error) {
        onNotice?.(`E-STOP を発射できません: ${error?.message || error}`, 'error');
      }
    }
    try {
      await postJson('/api/arm/manual/stop', {}, 2500);
    } catch {
      // E-STOP already latches the ROS-side motion halt.
    }
    if (status?.feedback_ok) syncTargetFromStatus(status);
    recomputePreview();
    render();
    await refreshSoon();
  }

  if (expandBtn) expandBtn.addEventListener('click', () => setFullscreen(!fullscreen));
  document.addEventListener('keydown', onKeyDown);
  if (enableEl) enableEl.addEventListener('click', () => { void toggleEnable(); });
  if (j4Input) {
    j4Input.addEventListener('input', () => {
      if (!canEdit()) return;
      const deg = Number(j4Input.value);
      if (!Number.isFinite(deg)) return;
      j4 = Math.min(j4Range.maxDeg, Math.max(j4Range.minDeg, deg)) * DEG;
      markEdited();
    });
  }
  if (gripInput) {
    gripInput.addEventListener('input', () => {
      if (!canEdit()) return;
      const mm = Number(gripInput.value);
      if (!Number.isFinite(mm)) return;
      gripper = clampGripper(geometry, mm / 1000);
      markEdited();
    });
  }
  if (speedInput) {
    speedInput.addEventListener('input', () => {
      syncSpeedFromInput();
      if (speedValEl) speedValEl.textContent = `${Math.round(speed * 100)}%`;
    });
  }
  if (openBtn) {
    openBtn.addEventListener('click', () => {
      if (!canEdit() || !geometry) return;
      gripper = clampGripper(geometry, 1);
      markEdited();
    });
  }
  if (closeBtn) {
    closeBtn.addEventListener('click', () => {
      if (!canEdit() || !geometry) return;
      gripper = clampGripper(geometry, 0);
      markEdited();
    });
  }
  if (viewResetBtn) {
    viewResetBtn.addEventListener('click', () => view.resetView());
  }
  if (applyBtn) applyBtn.addEventListener('click', () => { void apply(); });
  if (stopBtn) stopBtn.addEventListener('click', () => { void stopMotion(); });
  if (estopBtn) estopBtn.addEventListener('click', () => { void engageEstop(); });

  speedInput.value = String(Math.round(speed * 100));
  render();

  return {
    poll,
    refresh: refreshSoon,
    setFullscreen,
    dispose() {
      document.removeEventListener('keydown', onKeyDown);
      if (fullscreen) setFullscreen(false);
      view.dispose();
    },
  };
}
