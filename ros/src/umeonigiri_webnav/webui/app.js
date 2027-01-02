// SPDX-License-Identifier: MIT

import {
  fetchMapImage,
  getJson,
  onConnectionChange,
  postJson,
  secondsSinceLastSuccess,
} from './js/api.js';
import { createArmManual } from './js/arm_manual.js';
import { createArmPanel } from './js/arm_panel.js';
import { createCommandPalette } from './js/cmd_palette.js';
import { createCommandPanel } from './js/command_panel.js';
import { createDock } from './js/dock.js';
import { createEventLog } from './js/events.js';
import { createSignalStrip } from './js/instruments.js';
import { createMapReadout } from './js/map_readout.js';
import { createMapView } from './js/map_view.js';
import { createMapsDialog } from './js/maps_dialog.js';
import { createModePanel } from './js/mode_panel.js';
import { BUSY_STATES, createNavStatus, stateLabel, stateTone } from './js/nav_status.js';
import { createParamPanel } from './js/param_panel.js';
import { createRosbagControl } from './js/rosbag_control.js';
import { createShortcuts } from './js/shortcuts.js';
import { createTeleopPanel } from './js/teleop_panel.js';
import { createVisionDebug } from './js/vision_debug.js';
import { createVisionPanel } from './js/vision_panel.js';
import { createWaypointPanel } from './js/waypoints.js';
import { attachCopyFeedback } from './js/motion_kit.js';
import { clock, degrees, meters, position } from './js/format.js';
import { initTheme, onThemeChange } from './js/theme.js';

const el = (id) => document.getElementById(id);

// Theme preference must be applied before the map/arm views resolve their palette.
const theme = initTheme();
const THEME_LABELS = { system: 'システム', light: 'ライト', dark: 'ダーク' };
const themeBtn = el('btn-theme');

function syncThemeButton(pref) {
  if (!themeBtn) { return; }
  const label = THEME_LABELS[pref] || THEME_LABELS.system;
  themeBtn.dataset.themePref = pref;
  themeBtn.title = `テーマ切替 (Y): ${label}`;
  themeBtn.setAttribute('aria-label', `テーマ切替（現在: ${label}）`);
}

function toggleTheme() {
  const next = theme.cycle();
  syncThemeButton(next.pref);
}

syncThemeButton(theme.getPref());
themeBtn?.addEventListener('click', toggleTheme);
onThemeChange(({ pref }) => syncThemeButton(pref));

let urlSyncReady = false;
const VALID_TABS = new Set(['route', 'teleop', 'arm', 'cmd', 'log']);

function syncUrlState({ push = false } = {}) {
  if (!urlSyncReady || typeof window === 'undefined' || !window.history?.replaceState) { return; }
  const url = new URL(window.location.href);
  const tab = dock.currentTab();
  if (tab && tab !== 'route') { url.searchParams.set('tab', tab); }
  else { url.searchParams.delete('tab'); }
  if (rawLog.isWarnOnly()) { url.searchParams.set('log', 'warn'); }
  else { url.searchParams.delete('log'); }
  if (visionDebug.isOpen()) { url.searchParams.set('view', 'vision-debug'); }
  else { url.searchParams.delete('view'); }
  const next = `${url.pathname}${url.search}${url.hash}`;
  const cur = `${window.location.pathname}${window.location.search}${window.location.hash}`;
  if (next !== cur) {
    if (push && typeof window.history.pushState === 'function') {
      window.history.pushState(null, '', next);
    } else {
      window.history.replaceState(null, '', next);
    }
  }
}

const dock = createDock({
  dockEl: el('inspector-dock'),
  splitterEl: el('dock-splitter'),
  workbenchEl: el('workbench'),
  stageSwapBtn: el('btn-stage-swap'),
  camPanelEl: el('cam-panel'),
  camCollapseBtn: el('btn-cam-collapse'),
  tabButtons: {
    route: el('tab-route'),
    teleop: el('tab-teleop'),
    arm: el('tab-arm'),
    cmd: el('tab-cmd'),
    log: el('tab-log'),
  },
  tabPanes: {
    route: el('pane-route'),
    teleop: el('pane-teleop'),
    arm: el('pane-arm'),
    cmd: el('pane-cmd'),
    log: el('pane-log'),
  },
  warnBadgeEl: el('log-warn-badge'),
  jumpButtons: [...document.querySelectorAll('[data-jump-tab]')],
  onTabChange: (nextTab, prevTab) => {
    if (prevTab === 'teleop' && nextTab !== 'teleop') {
      teleopPanel.stopDrive();
    }
    if (prevTab === 'arm' && nextTab !== 'arm') {
      armManual.setFullscreen(false);
    }
    syncUrlState({ push: true });
  },
});

const rawLog = createEventLog({
  listEl: el('event-log'),
  toastsEl: el('toasts'),
  clearButton: el('btn-log-clear'),
  filterAllButton: el('btn-log-all'),
  filterWarnButton: el('btn-log-warn'),
  onFilterChange: () => syncUrlState({ push: true }),
});

const log = {
  info: (text) => rawLog.info(text),
  ok: (text) => rawLog.ok(text),
  warn: (text) => {
    dock.notifyWarn();
    rawLog.warn(text);
  },
  error: (text) => {
    dock.notifyWarn();
    rawLog.error(text);
  },
  undoable: (text, label, onClick, kind = 'warn') => {
    if (kind === 'warn' || kind === 'error') { dock.notifyWarn(); }
    rawLog.undoable(text, label, onClick, kind);
  },
};

const signals = createSignalStrip();
attachCopyFeedback(el('btn-copy-pose'), () => {
  const poseVal = document.querySelector('#gauge-pose [data-value]')?.textContent?.trim();
  const poseNote = document.querySelector('#gauge-pose [data-note]')?.textContent?.trim();
  if (poseVal && poseVal !== '—') { return `${poseVal} (${poseNote || ''})`.trim(); }
  const cursor = el('map-readout')?.textContent?.trim();
  return cursor && cursor !== '—' ? cursor : '0.00, 0.00';
});
let busy = false;
let cmdBusy = false;
let teleopBusy = false;
let estopEngaged = false;
let estopBusy = false;
let navReady = false;
let tourSubmitted = false;
let tourSending = false;
let coverageBusy = false;
let mapBusy = false;
let pendingForceMap = false;
let poseBusy = false;
let lastMapEtag = null;
let lastMapPollAt = 0;

// Resume tracking: after stopping mid-tour, next start resumes from the waypoint
// immediately following the last completed waypoint instead of restarting from #1.
let resumeIndex = 0;
let runBaseOffset = 0;

const readout = createMapReadout(el('map-readout'), el('map-zoom-readout'));

const followBtn = el('btn-follow');
const gridBtn = el('btn-grid');
let followMode = false;
let gridMode = true;

function syncFollowButton(on) {
  followMode = Boolean(on);
  followBtn.setAttribute('aria-pressed', String(followMode));
  followBtn.classList.toggle('is-active', followMode);
}

function syncGridButton(on) {
  gridMode = Boolean(on);
  gridBtn.setAttribute('aria-pressed', String(gridMode));
  gridBtn.classList.toggle('is-active', gridMode);
}

function syncProgressViews(activeGlobal = null, completedGlobal = resumeIndex) {
  const total = waypoints.count();
  const nextIdx = !busy && resumeIndex > 0 && resumeIndex < total ? resumeIndex : null;
  waypoints.setProgress({
    active: activeGlobal,
    completed: completedGlobal,
    nextResume: nextIdx,
  });
  mapView.setProgress({
    active: activeGlobal,
    completed: completedGlobal,
    nextResume: nextIdx,
  });
}

function resetResume() {
  resumeIndex = 0;
  runBaseOffset = 0;
  syncProgressViews(null, 0);
}

const mapScaleHudEl = el('map-scale-hud');
const mapScaleBarEl = el('map-scale-bar');
const mapScaleLabelEl = el('map-scale-label');

const mapView = createMapView({
  canvas: el('map-canvas'),
  stage: el('map-stage'),
  onCursor: readout.update,
  onZoom: readout.setZoom,
  onScale: (scaleInfo) => {
    if (!mapScaleHudEl || !mapScaleBarEl || !mapScaleLabelEl) { return; }
    if (!scaleInfo) {
      mapScaleHudEl.hidden = true;
      return;
    }
    mapScaleHudEl.hidden = false;
    mapScaleBarEl.style.width = `${scaleInfo.widthPx}px`;
    mapScaleLabelEl.textContent = scaleInfo.label;
  },
  onFollowChange: syncFollowButton,
  onDisplayPose: (pose) => {
    signals.setPose({ value: position(pose.x, pose.y), note: degrees(pose.yaw), tone: 'ok' });
  },
  onSelectWaypoint: (index) => {
    if (busy || tourSending) {
      log.warn('航行中は目的地を編集できません');
      return;
    }
    waypoints.openEdit(index);
  },
  onPlace: (point, yaw) => {
    if (busy || tourSending) {
      log.warn('航行中は目的地を追加できません');
      return;
    }
    waypoints.add({ x: point.x, y: point.y, yaw, stop: true });
    log.info(`目的地 ${waypoints.count()}: ${position(point.x, point.y)} m`);
  },
  onPose: async (point, yaw) => {
    if (busy || tourSending) {
      log.warn('航行中は初期位置を設定できません');
      return;
    }
    try {
      await postJson('/api/initialpose', { x: point.x, y: point.y, yaw });
      log.ok(`初期位置を設定 (${position(point.x, point.y)} m / ${degrees(yaw)})`);
    } catch (error) {
      log.error(`初期位置を設定できません: ${error.message}`);
    }
  },
  onNotice: (message) => log.warn(message),
  isArrowKeyBlocked: () => teleopPanel.isKeyboardDriveActive(),
});

const waypoints = createWaypointPanel({
  listEl: el('waypoint-list'),
  emptyEl: el('waypoint-empty'),
  countEl: el('tour-count'),
  distanceEl: el('tour-distance'),
  onHover: (index) => mapView.highlight(index),
  onCountChange: (change) => {
    const count = waypoints.count();
    if (change?.reason === 'delete' && Number.isInteger(change.index)) {
      if (change.index < resumeIndex) {
        resumeIndex = Math.max(0, resumeIndex - 1);
      }
    } else if (change?.reason === 'move' && Number.isInteger(change.from) && Number.isInteger(change.to)) {
      if (change.from < resumeIndex || change.to < resumeIndex) {
        resumeIndex = 0;
        runBaseOffset = 0;
      }
    }
    if (resumeIndex >= count) {
      resumeIndex = 0;
      runBaseOffset = 0;
    }
    mapView.setWaypoints(waypoints.list());
    syncProgressViews(null, resumeIndex);
    refreshActions();
  },
  defaults: () => mapView.getRobot(),
  isInside: (x, y) => mapView.contains(x, y),
  onNotice: (text) => log.info(text),
  dialogEl: el('point-dialog'),
  formEl: el('point-form'),
  titleEl: el('point-dialog-title'),
  xEl: el('point-x'),
  yEl: el('point-y'),
  yawEl: el('point-yaw'),
  stopEl: el('point-stop'),
  errorEl: el('point-error'),
  submitEl: el('point-submit'),
  cancelEl: el('point-cancel'),
  closeEl: el('point-close'),
  prevEl: el('point-prev'),
  nextEl: el('point-next'),
  reorderEl: el('point-reorder'),
});

const vision = createVisionPanel({
  stageEl: el('vision-stage'),
  imageEl: el('vision-stream'),
  emptyEl: el('vision-empty'),
  emptyTitleEl: el('vision-empty-title'),
  emptyDetailEl: el('vision-empty-detail'),
  badgeEl: el('vision-badge'),
  fpsEl: el('vision-fps'),
  ageEl: el('vision-age'),
  sizeEl: el('vision-size'),
  countEl: el('vision-count'),
  listEl: el('vision-detections'),
  sourceEl: el('vision-source'),
  toggleEl: el('btn-vision-toggle'),
  expandEl: el('btn-vision-expand'),
  dialogEl: el('vision-dialog'),
  dialogImgEl: el('vision-dialog-img'),
  dialogCloseEl: el('vision-dialog-close'),
  onNotice: (message, kind) => (kind === 'error' ? log.error(message) : log.info(message)),
  onState: (status) => {
    let note = '受信中';
    let tone = 'ok';
    if (!status.monitor) {
      note = '停止';
      tone = 'idle';
    } else if (!status.has_frame) {
      note = '映像待ち';
      tone = 'warn';
    } else if (status.stale) {
      note = '遅延';
      tone = 'warn';
    }
    signals.setVision({
      value: status.has_frame && Number.isFinite(status.fps) ? `${status.fps.toFixed(1)} fps` : '—',
      note,
      tone,
    });
  },
});

const visionDebug = createVisionDebug({
  rootEl: el('vision-debug-view'),
  stageEl: el('vdbg-stage'),
  frameEl: el('vdbg-frame'),
  imageEl: el('vdbg-image'),
  overlayEl: el('vdbg-overlay'),
  emptyEl: el('vdbg-empty'),
  emptyTitleEl: el('vdbg-empty-title'),
  emptyDetailEl: el('vdbg-empty-detail'),
  staleBannerEl: el('vdbg-stale-banner'),
  badgeEl: el('vdbg-badge'),
  metaEl: el('vdbg-meta'),
  countEl: el('vdbg-count'),
  fpsEl: el('vdbg-fps'),
  ageEl: el('vdbg-age'),
  resEl: el('vdbg-res'),
  toggleEl: el('btn-vdbg-toggle'),
  openButtonEl: el('btn-vision-debug'),
  closeButtonEl: el('btn-vision-debug-close'),
  onBeforeOpen: () => {
    teleopPanel.stopDrive({ sendRequest: false });
    el('map-pane').hidden = true;
    el('dock-splitter').hidden = true;
    el('inspector-dock').hidden = true;
    queueMicrotask(() => syncUrlState({ push: true }));
  },
  onAfterClose: () => {
    el('map-pane').hidden = false;
    el('dock-splitter').hidden = false;
    el('inspector-dock').hidden = false;
    mapView.resize();
    refreshAll(false);
    syncUrlState({ push: true });
  },
  onToggleMonitor: () => vision.toggle(),
  onNotice: (message, kind) => (kind === 'error' ? log.error(message) : log.info(message)),
});

const mode = createModePanel({
  badgeEl: el('mode-badge'),
  switchEl: el('btn-switch-mode'),
  saveEl: el('btn-save-map'),
  nameEl: el('map-name'),
  onNotice: (message, kind) => (kind === 'error' ? log.error(message) : log.info(message)),
});

const mapsDialog = createMapsDialog({
  dialogEl: el('maps-dialog'),
  openEl: el('btn-maps'),
  closeEl: el('maps-close'),
  refreshEl: el('maps-refresh'),
  listEl: el('maps-list'),
  statusEl: el('maps-status'),
  onNotice: (message, kind) => (kind === 'error' ? log.error(message) : log.info(message)),
});

const params = createParamPanel({
  dialogEl: el('param-dialog'),
  formEl: el('param-form'),
  openEl: el('btn-params'),
  closeEl: el('param-close'),
  nodeEl: el('param-node'),
  refreshEl: el('param-refresh'),
  filterEl: el('param-filter'),
  listEl: el('param-list'),
  statusEl: el('param-status'),
  onNotice: (message, kind) => (kind === 'error' ? log.error(message) : log.info(message)),
});

const rosbag = createRosbagControl({
  buttonEl: el('btn-rosbag'),
  labelEl: el('rosbag-label'),
  onNotice: (message, kind) => {
    if (kind === 'error') { log.error(message); }
    else if (kind === 'ok') { log.ok(message); }
    else { log.info(message); }
  },
});

const helpDialog = el('help-dialog');
el('btn-help').addEventListener('click', () => {
  if (!helpDialog.open) { helpDialog.showModal(); }
});
el('help-close').addEventListener('click', () => helpDialog.close());
helpDialog.addEventListener('click', (event) => {
  if (event.target === helpDialog) { helpDialog.close(); }
});

const progressBar = el('route-progress-bar');

function updateProgress(status) {
  if (!progressBar) { return; }
  const total = waypoints.count();
  const active =
    BUSY_STATES.has(status.state) &&
    Number.isInteger(status.waypoint_count) &&
    status.waypoint_count > 0;
  if (!active) {
    if (resumeIndex > 0 && total > 0) {
      const ratio = Math.min(1, resumeIndex / total);
      progressBar.style.transform = `scaleX(${ratio.toFixed(4)})`;
      progressBar.parentElement.classList.add('is-paused');
      progressBar.parentElement.classList.remove('is-active');
    } else {
      progressBar.style.transform = 'scaleX(0)';
      progressBar.parentElement.classList.remove('is-active', 'is-paused');
    }
    return;
  }
  const denom = Math.max(total, runBaseOffset + status.waypoint_count);
  const idx = runBaseOffset + (Number.isInteger(status.current_waypoint) ? status.current_waypoint : 0);
  const ratio = Math.max(0.04, Math.min(1, (idx + 0.5) / denom));
  progressBar.style.transform = `scaleX(${ratio.toFixed(4)})`;
  progressBar.parentElement.classList.add('is-active');
  progressBar.parentElement.classList.remove('is-paused');
}

const nav = createNavStatus({
  badgeEl: el('nav-badge'),
  messageEl: el('nav-message'),
  onSignal: (status) => {
    signals.setNav({
      value: stateLabel(status.state),
      note: status.nav2_ready ? 'Nav2 準備完了' : 'Nav2 待ち',
      tone: status.nav2_ready ? stateTone(status.state) : 'warn',
    });
    const ready = Boolean(status.nav2_ready);
    if (ready !== navReady) {
      navReady = ready;
      refreshActions();
    }
    const isRunning = BUSY_STATES.has(status.state);
    if (isRunning && Number.isInteger(status.current_waypoint)) {
      const globalActive = runBaseOffset + status.current_waypoint;
      const completedInRun = Number.isInteger(status.completed_waypoints)
        ? status.completed_waypoints
        : status.current_waypoint;
      syncProgressViews(globalActive, runBaseOffset + completedInRun);
    } else if (!isRunning) {
      syncProgressViews(null, resumeIndex);
    }
    updateProgress(status);
  },
  onState: (status, prev) => {
    const wasBusy = Boolean(prev && BUSY_STATES.has(prev.state));
    const routeOwned =
      tourSubmitted ||
      (wasBusy && !cmdBusy && status.waypoint_count === waypoints.count() - runBaseOffset);
    busy = BUSY_STATES.has(status.state);
    const navMsg = (typeof status?.message === 'string' && status.message.trim())
      ? status.message.trim()
      : null;
    document.title = navMsg ? `${navMsg} | Meister` : 'Meister';
    if (navMsg) {
      log.info(`航行: ${navMsg}`);
    }

    if (status.state === 'succeeded' && routeOwned) {
      tourSubmitted = false;
      resumeIndex = 0;
      runBaseOffset = 0;
      if (waypoints.count() > 0) {
        waypoints.clear({ force: true });
      }
      log.ok('全地点に到達しました。登録地点をリセットしました');
    } else if (
      (status.state === 'canceled' || status.state === 'failed' || status.state === 'error') &&
      routeOwned
    ) {
      tourSubmitted = false;
      const passedInRun = Number.isInteger(status.completed_waypoints)
        ? status.completed_waypoints
        : 0;
      const nextIdx = runBaseOffset + passedInRun;
      if (nextIdx >= waypoints.count() && waypoints.count() > 0) {
        resumeIndex = 0;
        runBaseOffset = 0;
        waypoints.clear({ force: true });
        log.ok('全地点を通過済みのため登録地点をリセットしました');
      } else {
        resumeIndex = Math.max(0, nextIdx);
        if (resumeIndex > 0) {
          log.info(`停止しました。次回は地点 ${resumeIndex + 1} から再開します`);
        }
      }
      syncProgressViews(null, resumeIndex);
    }
    refreshActions();
    updateProgress(status);
  },
});

function refreshActions() {
  const count = waypoints.count();
  const navLocked = busy || tourSending;
  const send = el('btn-send');
  send.disabled = count === 0 || navLocked || !navReady;
  if (!navReady) {
    send.textContent = '準備中';
  } else if (resumeIndex > 0 && resumeIndex < count) {
    send.textContent = `地点 ${resumeIndex + 1} から再開`;
  } else {
    send.textContent = '経由地を走行';
  }
  send.title = !navReady
    ? 'Nav2 の準備を待っています'
    : count === 0
      ? '目的地を追加してください'
      : resumeIndex > 0 && resumeIndex < count
        ? `通過済みを飛ばして地点 ${resumeIndex + 1}（残り ${count - resumeIndex} 地点）から再開`
        : '登録したルートへ出発 (Enter)';

  // Emergency stop must always remain clickable even while commands are in flight or after reload.
  el('btn-cancel').disabled = false;
  el('btn-undo').disabled = count === 0 || navLocked;
  el('btn-clear').disabled = count === 0 || navLocked;
  el('btn-reverse').disabled = count < 2 || navLocked;
  el('btn-add-home').disabled = navLocked;
  el('btn-coverage').disabled = navLocked || coverageBusy || !mapView.hasMap();
  const addCoord = el('btn-add-coord');
  addCoord.disabled = navLocked;
  addCoord.title = navLocked ? '航行中は目的地を追加できません' : '座標から目的地を追加';
  waypoints.setLocked(navLocked);
  mode.setLocked(navLocked);
}

async function loadMap(force = false) {
  if (document.hidden) { return; }
  if (mapBusy) {
    if (force) { pendingForceMap = true; }
    return;
  }
  const now = Date.now();
  const minInterval = !mapView.hasMap()
    ? 220
    : mode.currentMode() === 'mapping'
      ? 950
      : 1900;
  if (!force && now - lastMapPollAt < minInterval) { return; }
  lastMapPollAt = now;
  mapBusy = true;
  try {
    const meta = await getJson('/api/map');
    if (!meta.has_map) {
      signals.setMap({ value: '—', note: '未受信', tone: 'idle' });
      el('map-empty').hidden = false;
      el('map-live-stamp').hidden = true;
      lastMapEtag = null;
      return;
    }
    const fetched = await fetchMapImage(meta.image_url, force ? null : lastMapEtag);
    mapView.setMapMeta(meta);
    el('map-empty').hidden = true;
    const widthMeters = meta.width * meta.resolution;
    const heightMeters = meta.height * meta.resolution;
    signals.setMap({
      value: `${meters(widthMeters, 1)}×${meters(heightMeters, 1)}m`,
      note: `${meters(meta.resolution, 2)}m/px`,
      tone: mode.currentMode() === 'mapping' ? 'active' : 'ok',
    });
    const mapGauge = el('gauge-map');
    if (mapGauge) { mapGauge.title = `${meta.width}×${meta.height} セル`; }

    if (!fetched.unchanged) {
      lastMapEtag = fetched.etag;
      mapView.setImage(fetched.image);
      refreshActions();
      const stamp = el('map-live-stamp');
      stamp.textContent = `更新 ${clock()}`;
      stamp.hidden = false;
    }
  } catch {
    signals.setMap({ value: '—', note: '切断', tone: 'bad' });
  } finally {
    mapBusy = false;
    if (pendingForceMap) {
      pendingForceMap = false;
      loadMap(true);
    }
  }
}

// 60 fps exponential smoother for velocity HUD readout so numeric values glide cleanly.
const VEL_SMOOTH_TAU_S = 0.08;
const VEL_EPS_LIN = 0.002;
const VEL_EPS_ANG = 0.004;
let targetVel = null;
let displayVel = null;
let velFrame = 0;
let velLastMs = 0;
let prevRawPose = null;

function formatVelocityHud(vx, wz) {
  const lin = Math.abs(vx) < 0.005 ? 0 : vx;
  const angDeg = (Math.abs(wz) < 0.005 ? 0 : wz) * (180 / Math.PI);
  const sign = angDeg >= 0.5 ? '+' : '';
  return {
    value: lin.toFixed(2) + ' m/s',
    note: sign + Math.round(angDeg) + '°/s',
    tone: Math.abs(lin) >= 0.02 || Math.abs(angDeg) >= 2 ? 'active' : 'ok',
  };
}

function stepVelocitySmoothing(now) {
  velFrame = 0;
  if (!targetVel) { return; }
  if (!displayVel) {
    displayVel = { ...targetVel };
    velLastMs = now;
    signals.setVelocity(formatVelocityHud(displayVel.vx, displayVel.wz));
    return;
  }
  const dt = velLastMs > 0 ? Math.min(0.1, Math.max(0, (now - velLastMs) / 1000)) : 0;
  velLastMs = now;
  const dvx = targetVel.vx - displayVel.vx;
  const dwz = targetVel.wz - displayVel.wz;
  if (Math.abs(dvx) < VEL_EPS_LIN && Math.abs(dwz) < VEL_EPS_ANG) {
    displayVel = { ...targetVel };
    signals.setVelocity(formatVelocityHud(displayVel.vx, displayVel.wz));
    return;
  }
  const alpha = dt > 0 ? 1 - Math.exp(-dt / VEL_SMOOTH_TAU_S) : 0;
  if (alpha > 0) {
    displayVel.vx += dvx * alpha;
    displayVel.wz += dwz * alpha;
  }
  signals.setVelocity(formatVelocityHud(displayVel.vx, displayVel.wz));
  velFrame = requestAnimationFrame(stepVelocitySmoothing);
}

function setTargetVelocity(vx, wz) {
  targetVel = { vx, wz };
  if (!displayVel) {
    displayVel = { vx, wz };
    velLastMs = performance.now();
    signals.setVelocity(formatVelocityHud(displayVel.vx, displayVel.wz));
    return;
  }
  if (velFrame === 0) {
    velLastMs = performance.now();
    velFrame = requestAnimationFrame(stepVelocitySmoothing);
  }
}

async function pollPose() {
  if (document.hidden || poseBusy) { return; }
  poseBusy = true;
  try {
    const pose = await getJson('/api/pose');
    if (!pose.has_pose) {
      if (velFrame !== 0) {
        cancelAnimationFrame(velFrame);
        velFrame = 0;
      }
      signals.setPose({ value: '—', note: '未受信', tone: 'idle' });
      signals.setVelocity({ value: '—', note: '—', tone: 'idle' });
      targetVel = null;
      displayVel = null;
      prevRawPose = null;
      return;
    }
    const nowMs = performance.now();
    mapView.setRobot({
      x: pose.x,
      y: pose.y,
      yaw: pose.yaw,
      vx: pose.has_velocity && Number.isFinite(pose.vx) ? pose.vx : 0,
      vy: pose.has_velocity && Number.isFinite(pose.vy) ? pose.vy : 0,
      wz: pose.has_velocity && Number.isFinite(pose.wz) ? pose.wz : 0,
    });
    if (pose.has_velocity && Number.isFinite(pose.vx) && Number.isFinite(pose.wz)) {
      setTargetVelocity(pose.vx, pose.wz);
    } else if (prevRawPose) {
      const dt = (nowMs - prevRawPose.t) / 1000;
      if (dt > 0.01 && dt < 1.0) {
        const dx = pose.x - prevRawPose.x;
        const dy = pose.y - prevRawPose.y;
        const fwd = dx * Math.cos(pose.yaw) + dy * Math.sin(pose.yaw);
        const dyaw = Math.atan2(
          Math.sin(pose.yaw - prevRawPose.yaw),
          Math.cos(pose.yaw - prevRawPose.yaw),
        );
        setTargetVelocity(fwd / dt, dyaw / dt);
      }
    } else {
      setTargetVelocity(0, 0);
    }
    prevRawPose = { x: pose.x, y: pose.y, yaw: pose.yaw, t: nowMs };
  } catch {
    signals.setPose({ value: '—', note: '切断', tone: 'bad' });
    signals.setVelocity({ value: '—', note: '切断', tone: 'bad' });
  } finally {
    poseBusy = false;
  }
}

async function sendTour() {
  const all = waypoints.list();
  if (all.length === 0 || busy || tourSending || !navReady) { return; }
  teleopPanel.stopDrive({ sendRequest: false });
  const startIdx = resumeIndex > 0 && resumeIndex < all.length ? resumeIndex : 0;
  const slice = all.slice(startIdx);
  const prevBaseOffset = runBaseOffset;
  // Claim ownership before awaiting the HTTP response. The navigation worker can start and
  // publish a status transition before postJson resolves; without this the status poll sees
  // routeOwned == false and can miss the completion/cancel transition.
  runBaseOffset = startIdx;
  tourSubmitted = true;
  tourSending = true;
  refreshActions();
  try {
    const result = await postJson('/api/nav', { waypoints: slice });
    if (startIdx > 0) {
      log.ok(`地点 ${startIdx + 1} から再開しました（残り ${result.count} 地点）`);
    } else {
      log.ok(`${result.count} 地点への走行を開始しました`);
    }
  } catch (error) {
    // Only roll back if a status transition has not already settled this submission.
    if (tourSubmitted) {
      tourSubmitted = false;
      runBaseOffset = prevBaseOffset;
    }
    log.error(`ルートを送信できません: ${error.message}`);
  } finally {
    tourSending = false;
    refreshActions();
  }
}

async function startCoverage() {
  if (busy || tourSending || coverageBusy || !mapView.hasMap()) { return; }
  teleopPanel.stopDrive({ sendRequest: false });
  coverageBusy = true;
  refreshActions();
  try {
    const submit = navReady;
    const result = await postJson('/api/coverage', {
      spacing_m: 0.48,
      clearance_m: 0.30,
      submit,
    });
    const list = Array.isArray(result.waypoints) ? result.waypoints : [];
    if (list.length === 0) {
      log.warn('全面探索の経路を生成できませんでした');
      return;
    }
    resumeIndex = 0;
    runBaseOffset = 0;
    waypoints.set(list, { force: true });
    if (submit) {
      tourSubmitted = true;
      log.ok(`全面探索を開始（${list.length} 地点 / ${meters(result.total_distance_m)} m）`);
    } else {
      log.info(`全面探索ルートを作成（${list.length} 地点 / ${meters(result.total_distance_m)} m）`);
    }
  } catch (error) {
    log.error(`全面探索を開始できません: ${error.message}`);
  } finally {
    coverageBusy = false;
    refreshActions();
  }
}

let estopReleaseArmed = false;
let estopReleaseTimer = 0;

function clearEstopReleaseArm() {
  estopReleaseArmed = false;
  if (estopReleaseTimer !== 0) {
    clearTimeout(estopReleaseTimer);
    estopReleaseTimer = 0;
  }
}

function syncEstopButton() {
  const button = el('btn-estop');
  if (!button) { return; }
  button.setAttribute('aria-pressed', String(estopEngaged));
  if (!estopEngaged) {
    clearEstopReleaseArm();
    button.textContent = '非常停止';
    button.removeAttribute('aria-label');
    return;
  }
  if (estopReleaseArmed) {
    button.textContent = '再押下で解除';
    button.setAttribute('aria-label', '非常停止中。もう一度押すと解除します');
  } else {
    button.textContent = '非常停止中';
    button.setAttribute('aria-label', '非常停止中（クリックして解除確認へ）');
  }
}

function handleEstopClick() {
  if (!estopEngaged) {
    void setEstop(true);
    return;
  }
  if (!estopReleaseArmed) {
    estopReleaseArmed = true;
    syncEstopButton();
    estopReleaseTimer = setTimeout(() => {
      estopReleaseTimer = 0;
      if (estopReleaseArmed) {
        estopReleaseArmed = false;
        syncEstopButton();
      }
    }, 4000);
    return;
  }
  clearEstopReleaseArm();
  void setEstop(false);
}

async function setEstop(engage) {
  if (estopBusy) { return; }
  estopBusy = true;
  clearEstopReleaseArm();
  try {
    if (engage) teleopPanel.stopDrive({ sendRequest: false });
    const result = await postJson('/api/estop', { engage }, 4000);
    estopEngaged = Boolean(result.estop?.engaged ?? engage);
    syncEstopButton();
    if (engage) {
      log.warn('非常停止を発動しました（モーター停止・走行停止）');
    } else {
      log.ok('非常停止を解除しました。駆動モーターは手動タブの「モーター有効」で再度有効化してください');
    }
  } catch (error) {
    log.error(`非常停止を切り替えできません: ${error.message}`);
  } finally {
    estopBusy = false;
  }
}

async function callFoc(path, okText) {
  try {
    await postJson(path, {}, 4000);
    log.ok(okText);
  } catch (error) {
    log.error(`${okText} に失敗: ${error.message}`);
  }
}

async function pollEstop() {
  if (document.hidden) { return; }
  try {
    const status = await getJson('/api/estop', 1500);
    const next = Boolean(status.engaged);
    if (next !== estopEngaged) {
      estopEngaged = next;
      syncEstopButton();
    }
  } catch {
  }
}

async function cancelTour() {
  // Always allow emergency /api/cancel and /api/teleop/stop regardless of client-side flags.
  teleopPanel.stopDrive({ sendRequest: false });
  const results = await Promise.allSettled([
    postJson('/api/cancel'),
    postJson('/api/teleop/stop', {}, 1500),
  ]);
  if (results[0].status === 'fulfilled') {
    log.warn('停止を要求しました');
  } else {
    log.error(`停止を要求できません: ${results[0].reason?.message || results[0].reason}`);
  }
}

function clearRoute() {
  if (busy || tourSending || waypoints.count() === 0) { return; }
  const snapshot = waypoints.list();
  const prevResume = resumeIndex;
  resetResume();
  waypoints.clear();
  log.undoable('目的地を全消去しました', '元に戻す', () => {
    if (busy || tourSending) {
      log.warn('航行中は元に戻せません');
      return;
    }
    if (waypoints.count() > 0) {
      log.warn('新しい目的地があるため戻せません');
      return;
    }
    waypoints.set(snapshot);
    resumeIndex = prevResume;
    syncProgressViews(null, resumeIndex);
    refreshActions();
    log.info('目的地を復元しました');
  });
}

function undoLast() {
  if (busy || tourSending || waypoints.count() === 0) { return; }
  waypoints.undo();
  log.info('最後の目的地を取り消しました');
}

function toggleFollow() {
  const next = !followMode;
  syncFollowButton(next);
  mapView.setFollowRobot(next);
}

function toggleGrid() {
  const next = !gridMode;
  syncGridButton(next);
  mapView.setShowGrid(next);
}

el('btn-send').addEventListener('click', sendTour);
el('btn-cancel').addEventListener('click', cancelTour);
el('btn-estop').addEventListener('click', handleEstopClick);
el('btn-foc-arm').addEventListener('click', () => callFoc('/api/foc/arm', 'FOC をアームしました'));
el('btn-foc-stop').addEventListener('click', () => callFoc('/api/foc/stop', 'FOC を停止しました'));
el('btn-coverage').addEventListener('click', startCoverage);
el('btn-undo').addEventListener('click', undoLast);
el('btn-clear').addEventListener('click', clearRoute);
el('btn-add-coord').addEventListener('click', () => waypoints.openAdd());
el('btn-add-home').addEventListener('click', () => {
  if (busy || tourSending) { return; }
  waypoints.add({ x: 0, y: 0, yaw: 0, stop: true });
  log.info('原点 (0.00, 0.00) を追加しました');
});
el('btn-reverse').addEventListener('click', () => {
  if (busy || tourSending || waypoints.count() < 2) { return; }
  resetResume();
  // pi-lens-ignore: no-array-reverse-mutation-js -- waypoints.reverse() is the waypoint store API, not Array.prototype.reverse
  waypoints.reverse();
  log.info('目的地の順番を逆転しました');
});

el('btn-fit').addEventListener('click', () => {
  syncFollowButton(false);
  mapView.fit();
});
el('btn-zoom-in').addEventListener('click', () => mapView.zoomBy(1.3));
el('btn-zoom-out').addEventListener('click', () => mapView.zoomBy(1 / 1.3));
el('btn-clear-trail').addEventListener('click', () => {
  mapView.clearTrail();
  log.info('走行軌跡を消去しました');
});
followBtn.addEventListener('click', toggleFollow);
gridBtn.addEventListener('click', toggleGrid);

const panButton = el('btn-pan');
let panMode = false;
panButton.addEventListener('click', () => {
  panMode = !panMode;
  panButton.setAttribute('aria-pressed', String(panMode));
  panButton.classList.toggle('is-active', panMode);
  mapView.setPanMode(panMode);
});

onConnectionChange((online) => {
  el('offline').hidden = online;
  if (!online) { log.warn('サーバーに接続できません'); }
});

setInterval(() => {
  if (el('offline').hidden) { return; }
  const seconds = secondsSinceLastSuccess();
  el('offline-age').textContent =
    seconds === null ? '未受信' : `${Math.floor(seconds)} 秒前`;
}, 1000);

createShortcuts({
  actions: {
    fit: () => {
      syncFollowButton(false);
      mapView.fit();
    },
    toggleFollow,
    toggleGrid,
    zoomIn: () => mapView.zoomBy(1.3),
    zoomOut: () => mapView.zoomBy(1 / 1.3),
    undo: undoLast,
    clear: clearRoute,
    send: sendTour,
    startCoverage,
    cancel: cancelTour,
    toggleVision: () => vision.toggle(),
    toggleVisionDebug: () => visionDebug.toggle(),
    toggleRosbag: () => rosbag.toggle(),
    openParams: () => {
      teleopPanel.stopDrive();
      params.open();
    },
    tabRoute: () => dock.setTab('route'),
    tabTeleop: () => dock.setTab('teleop'),
    tabArm: () => dock.setTab('arm'),
    tabCmd: () => {
      dock.setTab('cmd');
      cmdPanel.focusInput();
    },
    tabLog: () => dock.setTab('log'),
    toggleTheme,
    openHelp: () => {
      teleopPanel.stopDrive();
      if (!helpDialog.open) { helpDialog.showModal(); }
    },
  },
  sendButton: el('btn-send'),
  cancelButton: el('btn-cancel'),
  isTeleopKeyBlocked: (key) =>
    teleopPanel.isKeyboardDriveActive() && key !== 'Escape' && key !== ' ',
});

const arm = createArmPanel({
  badgeEl: el('arm-badge'),
  stateEl: el('arm-state-raw'),
  targetEl: el('arm-target'),
  collectedEl: el('arm-collected'),
  accuracyEl: el('arm-accuracy'),
  pipelineEl: el('arm-pipeline'),
  progressEl: el('arm-progress'),
  progressCountEl: el('arm-progress-count'),
  progressBarEl: el('arm-progress-bar'),
  progressFillEl: el('arm-progress-fill'),
  triggerEl: el('btn-arm-trigger'),
  resetEl: el('btn-arm-reset'),
  stopToggleEl: el('btn-arm-stop-toggle'),
  onNotice: (message, kind) => {
    if (kind === 'error') { log.error(message); }
    else if (kind === 'warn') { log.warn(message); }
    else if (kind === 'ok') { log.ok(message); }
    else { log.info(message); }
  },
  onState: (status) => {
    let value = status.available ? status.label : '—';
    if (status.collected !== null) {
      value = status.targetCount > 0 ? `${status.collected}/${status.targetCount}` : `${status.collected}件`;
    }
    signals.setArm({
      value,
      note: status.label,
      tone: status.tone,
    });
  },
});

const armManual = createArmManual({
  panelEl: el('arm-manual'),
  badgeEl: el('arm-manual-badge'),
  msgEl: el('arm-manual-msg'),
  canvasEl: el('arm-manual-canvas'),
  expandBtn: el('btn-arm-manual-expand'),
  enableEl: el('btn-arm-manual-enable'),
  targetXyzEl: el('arm-manual-target-xyz'),
  tcpXyzEl: el('arm-manual-tcp-xyz'),
  jointsEl: el('arm-manual-joints'),
  gripperEl: el('arm-manual-gripper'),
  j4Input: el('arm-manual-j4'),
  j4ValEl: el('arm-manual-j4-val'),
  gripInput: el('arm-manual-grip'),
  gripValEl: el('arm-manual-grip-val'),
  speedInput: el('arm-manual-speed'),
  speedValEl: el('arm-manual-speed-val'),
  openBtn: el('btn-arm-grip-open'),
  closeBtn: el('btn-arm-grip-close'),
  viewResetBtn: el('btn-arm-view-reset'),
  applyBtn: el('btn-arm-manual-apply'),
  stopBtn: el('btn-arm-manual-stop'),
  estopBtn: el('btn-arm-manual-estop'),
  isActiveTab: () => dock.currentTab() === 'arm',
  onNotice: (message, kind) => {
    if (kind === 'error') { log.error(message); }
    else if (kind === 'warn') { log.warn(message); }
    else if (kind === 'ok') { log.ok(message); }
    else { log.info(message); }
  },
  onEstop: (engage) => setEstop(engage),
});

const cmdPanel = createCommandPanel({
  badgeEl: el('cmd-badge'),
  voiceBtn: el('cmd-voice-btn'),
  voiceStatusEl: el('cmd-voice-status'),
  autoExecEl: el('cmd-auto-exec'),
  formEl: el('cmd-form'),
  inputEl: el('cmd-input'),
  cancelEl: el('cmd-cancel-btn'),
  presetsEl: el('cmd-presets'),
  previewIntentEl: el('cmd-preview-intent'),
  previewTierEl: el('cmd-preview-tier'),
  previewSummaryEl: el('cmd-preview-summary'),
  candidatesEl: el('cmd-candidates'),
  previewJsonEl: el('cmd-preview-json'),
  getWaypoints: () => waypoints.list(),
  statusMsgEl: el('cmd-status-msg'),
  progressBarEl: el('cmd-progress-bar'),
  workingPillEl: el('cmd-working-pill'),
  workingPillLabelEl: el('cmd-working-pill-label'),
  historyEl: el('cmd-history'),
  onNotice: (message, kind) => {
    if (kind === 'error') { log.error(message); }
    else if (kind === 'warn') { log.warn(message); }
    else if (kind === 'ok') { log.ok(message); }
    else { log.info(message); }
  },
  onState: (status) => {
    if (status.running !== cmdBusy) {
      cmdBusy = status.running;
      refreshActions();
    }
  },
});

const teleopPanel = createTeleopPanel({
  badgeEl: el('teleop-badge'),
  cmdReadoutEl: el('teleop-cmd-readout'),
  padEl: el('teleop-pad'),
  stopBtn: el('btn-teleop-stop'),
  kbToggleEl: el('teleop-kb-enable'),
  linRangeEl: el('teleop-lin-range'),
  linValEl: el('teleop-lin-val'),
  angRangeEl: el('teleop-ang-range'),
  angValEl: el('teleop-ang-val'),
  modeButtons: {
    sync: el('btn-susp-sync'),
    differential: el('btn-susp-diff'),
    independent: el('btn-susp-indep'),
  },
  sliders: {
    rl: el('susp-rl'),
    rr: el('susp-rr'),
    bl: el('susp-bl'),
    br: el('susp-br'),
  },
  targetLabels: {
    rl: el('susp-rl-val'),
    rr: el('susp-rr-val'),
    bl: el('susp-bl-val'),
    br: el('susp-br-val'),
  },
  actualLabels: {
    rl: el('susp-rl-act'),
    rr: el('susp-rr-act'),
    bl: el('susp-bl-act'),
    br: el('susp-br-act'),
  },
  presetsEl: el('susp-presets'),
  resetSuspBtn: el('btn-susp-reset'),
  gamepadToggleEl: el('teleop-gamepad-enable'),
  gamepadBadgeEl: el('gamepad-badge'),
  gamepadNameEl: el('gamepad-name'),
  gamepadAxisLyEl: el('gamepad-axis-ly'),
  gamepadAxisRxEl: el('gamepad-axis-rx'),
  gamepadAxisLyValEl: el('gamepad-axis-ly-val'),
  gamepadAxisRxValEl: el('gamepad-axis-rx-val'),
  isActiveTab: () => dock.currentTab() === 'teleop',
  onNotice: (message, kind) => {
    if (kind === 'error') { log.error(message); }
    else if (kind === 'warn') { log.warn(message); }
    else if (kind === 'ok') { log.ok(message); }
    else { log.info(message); }
  },
  onState: ({ active }) => {
    if (active !== teleopBusy) {
      teleopBusy = active;
      refreshActions();
    }
  },
});

function refreshAll(forceMap = false) {
  loadMap(forceMap);
  pollPose();
  nav.poll();
  vision.poll();
  mode.poll();
  arm.poll();
  armManual.poll();
  cmdPanel.poll();
  teleopPanel.poll();
  rosbag.poll();
}

syncFollowButton(false);
syncGridButton(true);
syncEstopButton();
mapView.setWaypoints(waypoints.list());
refreshActions();
waypoints.render();
log.info('コンソールを起動しました');
refreshAll(true);

// Adaptive map polling: fast 250ms while waiting for initial SLAM map, then 1s/2s with ETag/304.
(function scheduleMapPoll() {
  let delay = 2000;
  if (!mapView.hasMap()) { delay = 250; }
  else if (mode.currentMode() === 'mapping') { delay = 1000; }
  setTimeout(async () => {
    try {
      if (!document.hidden) { await loadMap(false); }
    } catch {
    } finally {
      scheduleMapPoll();
    }
  }, delay);
})();
// 20 Hz pose/velocity polling paired with 60 fps interpolation keeps icon and HUD smooth.
setInterval(pollPose, 50);
setInterval(() => {
  if (!document.hidden) { mode.poll(); }
}, 3000);
// Adaptive nav status polling: 200ms during bringup/navigation, 750ms while idle.
(function scheduleNavPoll() {
  let delay = 750;
  if (!navReady) { delay = 200; }
  else if (busy) { delay = 250; }
  setTimeout(async () => {
    try {
      if (!document.hidden) { await nav.poll(); }
    } catch {
    } finally {
      scheduleNavPoll();
    }
  }, delay);
})();
setInterval(() => {
  if (!document.hidden) { vision.poll(); }
}, 200);
setInterval(() => {
  if (!document.hidden) { arm.poll(); }
}, 1500);
setInterval(() => {
  if (!document.hidden) { armManual.poll(); }
}, 400);
(function scheduleCmdPoll() {
  const delay = cmdBusy ? 250 : 1000;
  setTimeout(async () => {
    try {
      if (!document.hidden) { await cmdPanel.poll(); }
    } catch {
    } finally {
      scheduleCmdPoll();
    }
  }, delay);
})();
setInterval(() => {
  if (!document.hidden) { teleopPanel.poll(); }
}, 400);
setInterval(pollEstop, 1500);
setInterval(() => {
  if (!document.hidden) { rosbag.poll(); }
}, 2500);

document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    if (velFrame !== 0) {
      cancelAnimationFrame(velFrame);
      velFrame = 0;
    }
    return;
  }
  refreshAll(true);
});

void mapsDialog;

// Restore tab, log filter, and vision debug view from URL query parameters.
function applyUrlState() {
  if (typeof window === 'undefined') { return; }
  const params = new URLSearchParams(window.location.search);
  const tab = params.get('tab');
  if (tab && VALID_TABS.has(tab) && tab !== dock.currentTab()) {
    dock.setTab(tab);
  }
  const wantWarn = params.get('log') === 'warn';
  if (wantWarn !== rawLog.isWarnOnly()) {
    rawLog.setFilter(wantWarn, { silent: true });
  }
  const wantVision = params.get('view') === 'vision-debug';
  if (wantVision && !visionDebug.isOpen()) {
    visionDebug.open();
  } else if (!wantVision && visionDebug.isOpen()) {
    visionDebug.close();
  }
}

applyUrlState();
urlSyncReady = true;
syncUrlState();
window.addEventListener('popstate', () => {
  urlSyncReady = false;
  applyUrlState();
  urlSyncReady = true;
});

createCommandPalette({
  getActions: () => [
    { label: '自律ナビゲーション', group: 'タブ', shortcut: '1', keywords: 'nav route autonomy', run: () => el('tab-route')?.click() },
    { label: '手動操作 (Teleop)', group: 'タブ', shortcut: '2', keywords: 'manual wasd pad', run: () => el('tab-teleop')?.click() },
    { label: 'アーム操作', group: 'タブ', shortcut: '3', keywords: 'arm grasp', run: () => el('tab-arm')?.click() },
    { label: '音声・自然言語指令', group: 'タブ', shortcut: '4', keywords: 'cmd nlu voice', run: () => el('tab-cmd')?.click() },
    { label: 'イベントログ', group: 'タブ', shortcut: '5', keywords: 'log event warn', run: () => el('tab-log')?.click() },
    { label: '地図を全体表示', group: '地図', shortcut: 'F', keywords: 'fit zoom reset', run: () => el('btn-fit')?.click() },
    { label: 'ロボット追従 ON / OFF', group: '地図', shortcut: 'T', keywords: 'follow track', run: () => el('btn-follow')?.click() },
    { label: '1m 格子表示 ON / OFF', group: '地図', shortcut: 'G', keywords: 'grid', run: () => el('btn-grid')?.click() },
    { label: '移動モード ON / OFF', group: '地図', keywords: 'pan move', run: () => el('btn-pan')?.click() },
    { label: '走行軌跡を消去', group: '地図', keywords: 'trail clear', run: () => el('btn-clear-trail')?.click() },
    { label: '目的地を1つ戻す', group: 'ルート', shortcut: 'Z', keywords: 'undo waypoint', run: () => el('btn-undo')?.click() },
    { label: '目的地を全消去', group: 'ルート', shortcut: 'Shift+C', keywords: 'clear waypoints', run: () => el('btn-clear')?.click() },
    { label: '全面を探索', group: 'ルート', shortcut: 'Shift+S', keywords: 'coverage explore scan', run: () => el('btn-coverage')?.click() },
    { label: '現在の地図を保存', group: '地図', keywords: 'save map export', run: () => el('btn-save-map')?.click() },
    { label: '画像認識デバッグ画面', group: 'パネル', shortcut: 'D', keywords: 'vision debug camera', run: () => el('btn-vision-debug')?.click() },
    { label: '地図一覧を開く', group: 'パネル', keywords: 'maps dialog', run: () => el('btn-maps')?.click() },
    { label: 'ROS パラメータ設定', group: 'パネル', shortcut: 'P', keywords: 'param settings', run: () => el('btn-params')?.click() },
    { label: 'キーボード操作一覧', group: 'ヘルプ', shortcut: '?', keywords: 'help shortcuts', run: () => el('btn-help')?.click() },
    { label: 'テーマ切替（システム / ライト / ダーク）', group: '設定', shortcut: 'Y', keywords: 'theme dark light system toggleTheme', run: () => toggleTheme() },
  ],
});
