// SPDX-License-Identifier: MIT
'use strict';

import {
  fetchMapImage,
  getJson,
  onConnectionChange,
  postJson,
  secondsSinceLastSuccess,
} from './js/api.js';
import { createArmPanel } from './js/arm_panel.js';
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
import { createVisionPanel } from './js/vision_panel.js';
import { createWaypointPanel } from './js/waypoints.js';
import { clock, degrees, meters, position } from './js/format.js';

const el = (id) => document.getElementById(id);

const log = createEventLog({
  listEl: el('event-log'),
  toastsEl: el('toasts'),
  clearButton: el('btn-log-clear'),
  filterAllButton: el('btn-log-all'),
  filterWarnButton: el('btn-log-warn'),
});
const signals = createSignalStrip();
let busy = false;
let navReady = false;
let tourSubmitted = false;
let coverageBusy = false;
let mapBusy = false;
let poseBusy = false;
let lastMapEtag = null;
let lastMapPollAt = 0;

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

const mapView = createMapView({
  canvas: el('map-canvas'),
  stage: el('map-stage'),
  onCursor: readout.update,
  onZoom: readout.setZoom,
  onFollowChange: syncFollowButton,
  onSelectWaypoint: (index) => {
    if (busy) {
      log.warn('航行中は目的地を編集できません');
      return;
    }
    waypoints.openEdit(index);
  },
  onPlace: (point, yaw) => {
    if (busy) {
      log.warn('航行中は目的地を追加できません');
      return;
    }
    waypoints.add({ x: point.x, y: point.y, yaw });
    log.info(`目的地 ${waypoints.count()}: ${position(point.x, point.y)} m`);
  },
  onPose: async (point, yaw) => {
    if (busy) {
      log.warn('航行中は初期位置を設定できません');
      return;
    }
    try {
      await postJson('/api/initialpose', { x: point.x, y: point.y, yaw });
      log.ok(`初期位置を設定 (${position(point.x, point.y)} m / 向き ${degrees(yaw)})`);
    } catch (error) {
      log.error(`初期位置を設定できません: ${error.message}`);
    }
  },
  onNotice: (message) => log.warn(message),
});

const waypoints = createWaypointPanel({
  listEl: el('waypoint-list'),
  emptyEl: el('waypoint-empty'),
  countEl: el('tour-count'),
  distanceEl: el('tour-distance'),
  onHover: (index) => mapView.highlight(index),
  onCountChange: () => {
    mapView.setWaypoints(waypoints.list());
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
      note = '停止中';
      tone = 'idle';
    } else if (!status.has_frame) {
      note = '映像待ち';
      tone = 'warn';
    } else if (status.stale) {
      note = '古い';
      tone = 'warn';
    }
    signals.setVision({
      value: status.has_frame ? `${status.fps.toFixed(1)} fps` : '—',
      note,
      tone,
    });
  },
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
    if (kind === 'error') log.error(message);
    else if (kind === 'ok') log.ok(message);
    else log.info(message);
  },
});

const helpDialog = el('help-dialog');
el('btn-help').addEventListener('click', () => {
  if (!helpDialog.open) helpDialog.showModal();
});
el('help-close').addEventListener('click', () => helpDialog.close());
helpDialog.addEventListener('click', (event) => {
  if (event.target === helpDialog) helpDialog.close();
});

const progressBar = el('route-progress-bar');

function updateProgress(status) {
  if (!progressBar) return;
  const active =
    (status.state === 'navigating' || status.state === 'sending') &&
    Number.isInteger(status.waypoint_count) &&
    status.waypoint_count > 0;
  if (!active) {
    progressBar.style.width = '0%';
    progressBar.parentElement.classList.remove('is-active');
    return;
  }
  const idx = Number.isInteger(status.current_waypoint) ? status.current_waypoint : 0;
  const pct = Math.max(6, Math.min(100, ((idx + 0.5) / status.waypoint_count) * 100));
  progressBar.style.width = `${pct.toFixed(1)}%`;
  progressBar.parentElement.classList.add('is-active');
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
    const current =
      (status.state === 'navigating' || status.state === 'sending') &&
      Number.isInteger(status.current_waypoint)
        ? status.current_waypoint
        : null;
    waypoints.setActive(current);
    mapView.setActiveWaypoint(current);
    updateProgress(status);
  },
  onState: (status, prev) => {
    const wasBusy = Boolean(prev && BUSY_STATES.has(prev.state));
    busy = BUSY_STATES.has(status.state);
    refreshActions();
    document.title = `${status.message} — Meister`;
    log.info(`航行: ${status.message}`);

    // Unconditionally discard all registered waypoints once all destinations are reached
    // so the operator starts fresh from waypoint #1.
    if (status.state === 'succeeded' && (wasBusy || tourSubmitted)) {
      tourSubmitted = false;
      if (waypoints.count() > 0) {
        waypoints.clear({ force: true });
      }
      log.ok('全地点に到達しました。登録地点をリセットしました');
    } else if (status.state === 'canceled' || status.state === 'failed' || status.state === 'error') {
      tourSubmitted = false;
    }
  },
});

function refreshActions() {
  const count = waypoints.count();
  const send = el('btn-send');
  send.disabled = count === 0 || busy || !navReady;
  send.textContent = navReady ? 'ルート送信' : 'Nav2 待ち';
  send.title = !navReady
    ? 'Nav2 の準備を待っています'
    : count === 0
      ? '目的地を追加してください'
      : '';
  el('btn-cancel').disabled = !busy;
  el('btn-undo').disabled = count === 0 || busy;
  el('btn-clear').disabled = count === 0 || busy;
  el('btn-reverse').disabled = count < 2 || busy;
  el('btn-add-home').disabled = busy;
  el('btn-coverage').disabled = busy || coverageBusy || !mapView.hasMap();
  const addCoord = el('btn-add-coord');
  addCoord.disabled = busy;
  addCoord.title = busy ? '航行中は目的地を追加できません' : '座標から目的地を追加';
  waypoints.setLocked(busy);
  mode.setLocked(busy);
}

async function loadMap(force = false) {
  if (document.hidden || mapBusy) return;
  const now = Date.now();
  const minInterval = mode.currentMode() === 'mapping' ? 950 : 1900;
  if (!force && now - lastMapPollAt < minInterval) return;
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
    mapView.setMapMeta(meta);
    el('map-empty').hidden = true;
    const widthMeters = meta.width * meta.resolution;
    const heightMeters = meta.height * meta.resolution;
    signals.setMap({
      value: `${meters(widthMeters, 1)}×${meters(heightMeters, 1)} m`,
      note: `${meters(meta.resolution, 2)} m/px`,
      tone: mode.currentMode() === 'mapping' ? 'active' : 'ok',
    });
    el('gauge-map').title = `${meta.width}×${meta.height} セル`;

    const fetched = await fetchMapImage(meta.image_url, force ? null : lastMapEtag);
    if (!fetched.unchanged) {
      lastMapEtag = fetched.etag;
      mapView.setImage(fetched.image);
      refreshActions();
      const stamp = el('map-live-stamp');
      stamp.textContent = `更新 ${clock()}`;
      stamp.hidden = false;
    }
  } catch {
    signals.setMap({ value: '—', note: '未接続', tone: 'bad' });
  } finally {
    mapBusy = false;
  }
}

async function pollPose() {
  if (document.hidden || poseBusy) return;
  poseBusy = true;
  try {
    const pose = await getJson('/api/pose');
    if (!pose.has_pose) {
      signals.setPose({ value: '—', note: '未受信', tone: 'idle' });
      return;
    }
    mapView.setRobot({ x: pose.x, y: pose.y, yaw: pose.yaw });
    signals.setPose({ value: position(pose.x, pose.y), note: degrees(pose.yaw), tone: 'ok' });
  } catch {
    signals.setPose({ value: '—', note: '未接続', tone: 'bad' });
  } finally {
    poseBusy = false;
  }
}

async function sendTour() {
  const tour = waypoints.list();
  if (tour.length === 0 || busy) return;
  try {
    const result = await postJson('/api/nav', { waypoints: tour });
    tourSubmitted = true;
    log.ok(`${result.count} 地点へのルートを送信しました`);
  } catch (error) {
    log.error(`ルートを送信できません: ${error.message}`);
  }
}

async function startCoverage() {
  if (busy || coverageBusy || !mapView.hasMap()) return;
  coverageBusy = true;
  refreshActions();
  try {
    const submit = navReady;
    const result = await postJson('/api/coverage', {
      spacing_m: 0.48,
      clearance_m: 0.40,
      submit,
    });
    const list = Array.isArray(result.waypoints) ? result.waypoints : [];
    if (list.length === 0) {
      log.warn('全面探索の経路を生成できませんでした');
      return;
    }
    waypoints.set(list);
    if (submit) {
      tourSubmitted = true;
      log.ok(
        `全面探索を開始しました（${list.length} 地点 / 合計 ${meters(result.total_distance_m)} m）`,
      );
    } else {
      log.info(
        `全面探索ルートを作成しました（${list.length} 地点 / ${meters(result.total_distance_m)} m）。Nav2 準備後に送信できます`,
      );
    }
  } catch (error) {
    log.error(`全面探索を開始できません: ${error.message}`);
  } finally {
    coverageBusy = false;
    refreshActions();
  }
}

async function cancelTour() {
  if (!busy) return;
  try {
    await postJson('/api/cancel');
    log.warn('停止を要求しました');
  } catch (error) {
    log.error(`停止を要求できません: ${error.message}`);
  }
}

function clearRoute() {
  if (busy || waypoints.count() === 0) return;
  const snapshot = waypoints.list();
  waypoints.clear();
  log.undoable('目的地をすべて消しました', '元に戻す', () => {
    if (busy) {
      log.warn('航行中は元に戻せません');
      return;
    }
    if (waypoints.count() > 0) {
      log.warn('新しい目的地があるため、全消去は元に戻せません');
      return;
    }
    waypoints.set(snapshot);
    log.info('目的地を元に戻しました');
  });
}

function undoLast() {
  if (busy || waypoints.count() === 0) return;
  waypoints.undo();
  log.info('最後の目的地を消しました');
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
el('btn-coverage').addEventListener('click', startCoverage);
el('btn-undo').addEventListener('click', undoLast);
el('btn-clear').addEventListener('click', clearRoute);
el('btn-reverse').addEventListener('click', () => {
  waypoints.reverse();
  log.info('目的地の順番を逆転しました');
});
el('btn-add-home').addEventListener('click', () => {
  if (busy) return;
  if (mapView.hasMap() && !mapView.contains(0, 0)) {
    log.warn('原点 (0, 0) は現在の地図の範囲外です');
    return;
  }
  waypoints.add({ x: 0, y: 0, yaw: 0 });
  log.info('原点 (0.00, 0.00 m) を目的地に追加しました');
});
el('btn-add-coord').addEventListener('click', () => waypoints.openAdd());
el('btn-fit').addEventListener('click', () => mapView.fit());
followBtn.addEventListener('click', toggleFollow);
gridBtn.addEventListener('click', toggleGrid);
el('btn-zoom-in').addEventListener('click', () => mapView.zoomBy(1.25));
el('btn-zoom-out').addEventListener('click', () => mapView.zoomBy(1 / 1.25));
el('btn-clear-trail').addEventListener('click', () => {
  mapView.clearTrail();
  log.info('軌跡を消しました');
});

let panMode = false;
const panButton = el('btn-pan');
panButton.addEventListener('click', () => {
  panMode = !panMode;
  panButton.setAttribute('aria-pressed', String(panMode));
  mapView.setPanMode(panMode);
  document.documentElement.classList.toggle('pan-mode', panMode);
});

createShortcuts({
  sendButton: el('btn-send'),
  cancelButton: el('btn-cancel'),
  actions: {
    fit: () => mapView.fit(),
    toggleFollow,
    toggleGrid,
    startCoverage,
    undo: undoLast,
    clear: clearRoute,
    toggleVision: () => el('btn-vision-toggle').click(),
    toggleRosbag: () => rosbag.toggle(),
    openParams: () => params.open(),
    openHelp: () => {
      if (!helpDialog.open) helpDialog.showModal();
    },
    zoomIn: () => mapView.zoomBy(1.25),
    zoomOut: () => mapView.zoomBy(1 / 1.25),
    send: sendTour,
    cancel: cancelTour,
  },
});

onConnectionChange((online) => {
  el('offline').hidden = online;
  if (!online) log.warn('サーバーに接続できません');
});

setInterval(() => {
  if (el('offline').hidden) return;
  const seconds = secondsSinceLastSuccess();
  el('offline-age').textContent =
    seconds === null ? 'まだ値がありません' : `最後の受信 ${Math.round(seconds)} 秒前`;
}, 1000);

const arm = createArmPanel({
  badgeEl: el('arm-badge'),
  stateEl: el('arm-state-raw'),
  targetEl: el('arm-target'),
  collectedEl: el('arm-collected'),
  accuracyEl: el('arm-accuracy'),
  pipelineEl: el('arm-pipeline'),
  triggerEl: el('btn-arm-trigger'),
  resetEl: el('btn-arm-reset'),
  stopToggleEl: el('btn-arm-stop-toggle'),
  onNotice: (message, kind) => {
    if (kind === 'error') log.error(message);
    else if (kind === 'warn') log.warn(message);
    else if (kind === 'ok') log.ok(message);
    else log.info(message);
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

function refreshAll(forceMap = false) {
  loadMap(forceMap);
  pollPose();
  nav.poll();
  vision.poll();
  mode.poll();
  arm.poll();
  rosbag.poll();
}

syncFollowButton(false);
syncGridButton(true);
mapView.setWaypoints(waypoints.list());
refreshActions();
waypoints.render();
log.info('コンソールを初期化しました');
refreshAll(true);

// Low-overhead polling (ETag/304 skips unchanged map frames at 0 bytes).
setInterval(() => loadMap(false), 1500);
setInterval(pollPose, 250);
setInterval(() => {
  if (!document.hidden) mode.poll();
}, 3000);
setInterval(() => {
  if (!document.hidden) nav.poll();
}, 400);
setInterval(() => {
  if (!document.hidden) vision.poll();
}, 1000);
setInterval(() => {
  if (!document.hidden) arm.poll();
}, 1000);
setInterval(() => {
  if (!document.hidden) rosbag.poll();
}, 1500);

document.addEventListener('visibilitychange', () => {
  if (document.hidden) return;
  refreshAll(true);
});

// Keep mapsDialog reference used cleanly.
void mapsDialog;
