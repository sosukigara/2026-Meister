// SPDX-License-Identifier: MIT
// Unit tests for WebUI NLU helpers, API transport, and panel/map state edge cases.
import assert from 'node:assert/strict';
import test from 'node:test';

import {
  clampMetric,
  maskSlotsForClassifier,
  normalizeText,
  parseJapaneseNumber,
  parseKanaNumber,
  roundMetric,
  toHiragana,
} from '../webui/js/nlu/nlu_text.js';
import {
  buildCommandForResolvedIntent,
  clearParseCache,
  parseCommand,
} from '../webui/js/nlu/nlu.js';
import {
  loadAliases,
  lookupAlias,
  normalizeAliasKey,
  saveAlias,
} from '../webui/js/nlu/nlu_aliases.js';
import {
  fetchMapImage,
  getJson,
  onConnectionChange,
} from '../webui/js/api.js';
import { summarizeParsed } from '../webui/js/command_panel.js';
import {
  armJointPositions,
  clampGripper,
  clampToWorkspace,
  forwardKinematics,
  insideWorkspace,
  solvePositionIkFixedJ4,
} from '../webui/js/arm_kinematics.js';
import {
  buildVisionOverlay,
  computeCenter,
  createVisionDebug,
  fitImageRect,
  mapBoxToOverlay,
  normalizeDetection,
  resolveVisionState,
} from '../webui/js/vision_debug.js';

function createFakeElement(tag = 'div') {
  const listeners = new Map();
  const attrs = new Map();
  const classes = new Set();
  const el = {
    tagName: tag.toUpperCase(),
    dataset: {},
    style: {
      setProperty(k, v) { this[k] = v; },
    },
    textContent: '',
    value: '',
    checked: false,
    disabled: false,
    hidden: false,
    open: false,
    naturalWidth: 0,
    src: '',
    children: [],
    classList: {
      add: (c) => classes.add(c),
      remove: (c) => classes.delete(c),
      toggle: (c, force) => (force === undefined ? (classes.has(c) ? classes.delete(c) : classes.add(c)) : (force ? classes.add(c) : classes.delete(c))),
      contains: (c) => classes.has(c),
    },
    addEventListener(type, fn) {
      if (!listeners.has(type)) listeners.set(type, new Set());
      listeners.get(type).add(fn);
    },
    removeEventListener(type, fn) {
      listeners.get(type)?.delete(fn);
    },
    dispatch(type, event = {}) {
      for (const fn of [...(listeners.get(type) || [])]) {
        fn({ target: el, preventDefault() {}, ...event });
      }
    },
    setAttribute(k, v) { attrs.set(k, String(v)); },
    getAttribute(k) { return attrs.get(k) ?? null; },
    removeAttribute(k) {
      attrs.delete(k);
      if (k === 'src') el.src = '';
    },
    replaceChildren(...nodes) { el.children = [...nodes]; },
    append(...nodes) { el.children.push(...nodes); },
    appendChild(node) { el.children.push(node); return node; },
    querySelectorAll() { return []; },
    querySelector() { return null; },
    blur() {},
    focus() {},
    click() { el.dispatch('click'); },
    showModal() { el.open = true; },
    close() {
      if (!el.open) return;
      el.open = false;
      el.dispatch('close');
    },
  };
  return el;
}

test('nlu_text: roundMetric and clampMetric guard NaN, Infinity, and negative values', () => {
  assert.equal(roundMetric(1.23456), 1.235);
  assert.equal(roundMetric(Number.NaN), 0);
  assert.equal(roundMetric(Number.POSITIVE_INFINITY), 0);

  assert.deepEqual(clampMetric(Number.NaN, 10), { value: 0, clamped: true });
  assert.deepEqual(clampMetric(Number.NEGATIVE_INFINITY, 10), { value: 0, clamped: true });
  assert.deepEqual(clampMetric(-2, 10), { value: 0, clamped: true });
  assert.deepEqual(clampMetric(15, 10), { value: 10, clamped: true });
  assert.deepEqual(clampMetric(3.5, 10), { value: 3.5, clamped: false });
});

test('nlu_text: maskSlotsForClassifier masks repeated units and speed hints globally', () => {
  const masked = maskSlotsForClassifier('ゆっくり2メートル進んで1メートル戻ってゆっくり90度と45度');
  assert.equal((masked.match(/<DIST>/g) || []).length, 2);
  assert.equal((masked.match(/<ANGLE>/g) || []).length, 2);
  assert.equal((masked.match(/<SPEED>/g) || []).length, 2);
  assert.equal(maskSlotsForClassifier(null), '');
});

test('nlu_text: number and kana exports match expected conversions', () => {
  assert.equal(toHiragana('メートル'), 'めーとる');
  assert.equal(normalizeText('　２．５ メートル　'), '2.5メートル');
  assert.equal(parseJapaneseNumber('二点五'), 2.5);
  assert.equal(parseKanaNumber('にてんご'), 2.5);
});

test('nlu_aliases: blocks prototype chain keys and stores normal aliases safely', () => {
  const store = new Map();
  const prevStorage = globalThis.localStorage;
  globalThis.localStorage = {
    getItem: (k) => (store.has(k) ? store.get(k) : null),
    setItem: (k, v) => store.set(k, String(v)),
  };
  try {
    assert.equal(lookupAlias('constructor', {}), null);
    assert.equal(lookupAlias('toString', {}), null);
    assert.equal(lookupAlias('__proto__', {}), null);
    assert.equal(saveAlias('constructor', '前に進んで'), false);
    assert.equal(saveAlias('__proto__', '前に進んで'), false);
    assert.equal(saveAlias('前進ゴー！', '前に1m進んで'), true);
    assert.equal(normalizeAliasKey('前進ゴー！'), '前進ゴー');
    assert.equal(lookupAlias('前進ゴー'), '前に1m進んで');
    assert.equal(loadAliases()['前進ゴー'], '前に1m進んで');
  } finally {
    globalThis.localStorage = prevStorage;
  }
});

test('nlu: parseCommand protects cache from caller mutation and handles invalid Date', () => {
  clearParseCache();
  const first = parseCommand('前に2メートル進んで', new Date('invalid'));
  assert.equal(first.intent, 'move');
  assert.equal(first.command.linear_x_m, 2);
  assert.ok(!Number.isNaN(Date.parse(first.timestamp)));

  // Mutate returned nested object; subsequent cached call must remain intact.
  first.command.linear_x_m = 999;
  const second = parseCommand('前に2メートル進んで');
  assert.equal(second.command.linear_x_m, 2);

  const built = buildCommandForResolvedIntent(
    { intent: 'stop', similarity: 0.95 },
    'とめて',
    'とめて',
    new Date('invalid'),
  );
  assert.equal(built.intent, 'stop');
  assert.ok(!Number.isNaN(Date.parse(built.timestamp)));
});

test('command_panel: summarizeParsed handles sequences and unknown commands', () => {
  assert.equal(summarizeParsed(null), '指令として認識できません');
  assert.equal(
    summarizeParsed({
      intent: 'sequence',
      commands: [
        { action: 'move', linear_x_m: 1.5, speed: 'slow' },
        { action: 'grasp' },
      ],
    }),
    '前進 1.5m + (低速) → 自動把持',
  );
});

test('api: onConnectionChange unsubscribes, timeout+external signal fallback works, fetchMapImage tracks connectivity', async () => {
  const prevFetch = globalThis.fetch;
  const prevAny = AbortSignal.any;
  const events = [];
  const unsub = onConnectionChange((online) => events.push(online));

  try {
    // 1. Combined signal fallback when AbortSignal.any is unavailable
    AbortSignal.any = undefined;
    const ext = new AbortController();
    let seenSignal = null;
    globalThis.fetch = async (_url, opts) => {
      seenSignal = opts.signal;
      return {
        ok: true,
        status: 200,
        json: async () => ({ ok: true }),
      };
    };
    const data = await getJson('/api/test', 200, ext.signal);
    assert.deepEqual(data, { ok: true });
    assert.ok(seenSignal instanceof AbortSignal);

    // 2. fetchMapImage failure transitions connection offline after 2 failures, then recovers
    globalThis.fetch = async () => {
      throw new Error('network down');
    };
    await assert.rejects(() => fetchMapImage('/api/map.png', null, 200));
    await assert.rejects(() => fetchMapImage('/api/map.png', null, 200));
    assert.equal(events.at(-1), false);

    globalThis.fetch = async () => ({
      ok: true,
      status: 304,
      headers: new Headers(),
    });
    const imgRes = await fetchMapImage('/api/map.png', '"abc"', 200);
    assert.deepEqual(imgRes, { unchanged: true, etag: '"abc"' });
    assert.equal(events.at(-1), true);

    const beforeUnsubLen = events.length;
    unsub();
    globalThis.fetch = async () => {
      throw new Error('network down again');
    };
    await assert.rejects(() => fetchMapImage('/api/map.png', null, 200));
    await assert.rejects(() => fetchMapImage('/api/map.png', null, 200));
    assert.equal(events.length, beforeUnsubLen);
  } finally {
    AbortSignal.any = prevAny;
    globalThis.fetch = prevFetch;
    unsub();
  }
});

test('vision_panel: image error reconnects after retry delay and visibilitychange cancels/resumes cleanly', async () => {
  const prevDoc = globalThis.document;
  const prevWin = globalThis.window;
  const prevFetch = globalThis.fetch;
  const prevSetTimeout = globalThis.setTimeout;
  const prevClearTimeout = globalThis.clearTimeout;

  const docListeners = new Map();
  const timers = new Map();
  let nextTimerId = 1;

  globalThis.window = { addEventListener() {} };
  globalThis.document = {
    readyState: 'complete',
    hidden: false,
    addEventListener(type, fn) {
      if (!docListeners.has(type)) docListeners.set(type, new Set());
      docListeners.get(type).add(fn);
    },
    createElement: (tag) => createFakeElement(tag),
  };
  globalThis.setTimeout = (fn) => {
    const id = nextTimerId++;
    timers.set(id, fn);
    return id;
  };
  globalThis.clearTimeout = (id) => {
    timers.delete(id);
  };
  globalThis.fetch = async () => ({
    ok: true,
    status: 200,
    json: async () => ({
      monitor: true,
      has_frame: true,
      stale: false,
      fps: 12.3,
      frame_age_ms: 40,
      width: 640,
      height: 480,
      detection_count: 0,
      detections: [],
      publishers: { detection_image: true },
    }),
  });

  try {
    const { createVisionPanel } = await import('../webui/js/vision_panel.js');
    const imageEl = createFakeElement('img');
    const panel = createVisionPanel({
      stageEl: createFakeElement('div'),
      imageEl,
      emptyEl: createFakeElement('div'),
      emptyTitleEl: createFakeElement('div'),
      emptyDetailEl: createFakeElement('div'),
      badgeEl: createFakeElement('span'),
      fpsEl: createFakeElement('span'),
      ageEl: createFakeElement('span'),
      sizeEl: createFakeElement('span'),
      countEl: createFakeElement('span'),
      listEl: createFakeElement('ul'),
      sourceEl: createFakeElement('span'),
      toggleEl: createFakeElement('button'),
      expandEl: createFakeElement('button'),
      dialogEl: createFakeElement('dialog'),
      dialogImgEl: createFakeElement('img'),
      dialogCloseEl: createFakeElement('button'),
      onState() {},
      onNotice() {},
    });

    await panel.poll();
    assert.ok(imageEl.src.startsWith('/api/vision.mjpg?t='));

    // Trigger image error -> clears src and schedules retry
    imageEl.dispatch('error');
    assert.equal(imageEl.src, '');
    assert.equal(timers.size, 1);

    // Fire retry timer -> must immediately reconnect stream
    const [retryId, retryFn] = [...timers.entries()][0];
    timers.delete(retryId);
    retryFn();
    assert.ok(imageEl.src.startsWith('/api/vision.mjpg?t='));

    // Trigger error again, then hide tab -> pending retry timer must be canceled
    imageEl.dispatch('error');
    assert.equal(timers.size, 1);
    globalThis.document.hidden = true;
    for (const fn of docListeners.get('visibilitychange') || []) fn();
    assert.equal(timers.size, 0);

    // Returning visible resumes stream immediately
    globalThis.document.hidden = false;
    for (const fn of docListeners.get('visibilitychange') || []) fn();
    assert.ok(imageEl.src.startsWith('/api/vision.mjpg?t='));
  } finally {
    globalThis.document = prevDoc;
    globalThis.window = prevWin;
    globalThis.fetch = prevFetch;
    globalThis.setTimeout = prevSetTimeout;
    globalThis.clearTimeout = prevClearTimeout;
  }
});

test('teleop_panel: stopDrive clears local drive state synchronously before async gamepad disable', async () => {
  const prevDoc = globalThis.document;
  const prevWin = globalThis.window;
  const prevFetch = globalThis.fetch;

  const calls = [];
  let releaseDisable;
  const disableBarrier = new Promise((resolve) => { releaseDisable = resolve; });

  globalThis.window = { addEventListener() {} };
  globalThis.document = {
    hidden: false,
    addEventListener() {},
    querySelector() { return null; },
  };
  globalThis.fetch = async (url, opts) => {
    calls.push({ url, body: opts?.body || null });
    if (url === '/api/teleop/gamepad/enable' && opts?.body === '{"enabled":false}') {
      await disableBarrier;
    }
    return {
      ok: true,
      status: 200,
      json: async () => ({ available: true, connected: true, enabled: true }),
    };
  };

  try {
    const { createTeleopPanel } = await import('../webui/js/teleop_panel.js');
    const padBtn = createFakeElement('button');
    padBtn.dataset.dir = 'f';
    const padEl = createFakeElement('div');
    padEl.querySelectorAll = (sel) => (sel === '[data-dir]' || sel === '.pad-btn.is-pressed' ? [padBtn] : []);
    const gamepadToggleEl = createFakeElement('input');
    const badgeEl = createFakeElement('span');

    const panel = createTeleopPanel({
      badgeEl,
      cmdReadoutEl: createFakeElement('span'),
      padEl,
      stopBtn: createFakeElement('button'),
      kbToggleEl: createFakeElement('input'),
      linRangeEl: Object.assign(createFakeElement('input'), { value: '0.2' }),
      linValEl: createFakeElement('span'),
      angRangeEl: Object.assign(createFakeElement('input'), { value: '0.6' }),
      angValEl: createFakeElement('span'),
      modeButtons: {},
      sliders: {},
      targetLabels: {},
      actualLabels: {},
      presetsEl: null,
      resetSuspBtn: null,
      gamepadToggleEl,
      gamepadBadgeEl: createFakeElement('span'),
      gamepadNameEl: createFakeElement('span'),
      gamepadAxisLyEl: null,
      gamepadAxisRxEl: null,
      gamepadAxisLyValEl: null,
      gamepadAxisRxValEl: null,
      isActiveTab: () => true,
      onNotice() {},
      onState() {},
    });

    // Arm gamepad first
    gamepadToggleEl.checked = true;
    gamepadToggleEl.dispatch('change');
    await new Promise((r) => setTimeout(r, 10));

    // Press forward button to start drive loop
    padBtn.dispatch('pointerdown', { button: 0, pointerId: 1 });
    assert.equal(padBtn.classList.contains('is-pressed'), true);

    // Call stopDrive() while disableGamepad() is blocked on network
    const stopPromise = panel.stopDrive();
    // Local pad press and badge MUST already be cleared synchronously before disableBarrier resolves
    assert.equal(padBtn.classList.contains('is-pressed'), false);
    assert.equal(badgeEl.dataset.tone, 'idle');

    releaseDisable();
    await stopPromise;
    assert.ok(calls.some((c) => c.url === '/api/teleop/stop'));
  } finally {
    globalThis.document = prevDoc;
    globalThis.window = prevWin;
    globalThis.fetch = prevFetch;
  }
});

test('vision_debug: normalizeDetection accepts legacy center and bbox top-left + explicit center schemas', () => {
  // Legacy /api/vision ROS Detection2D shape: x/y is the bbox center.
  const legacy = normalizeDetection({ label: 'bottle', score: 0.87, x: 320, y: 240, width: 100, height: 80 });
  assert.equal(legacy.label, 'bottle');
  assert.equal(legacy.score, 0.87);
  assert.equal(legacy.left, 270);
  assert.equal(legacy.top, 200);
  assert.equal(legacy.cx, 320);
  assert.equal(legacy.cy, 240);

  // Debug bbox shape: x/y top-left, w/h size, explicit cx/cy center, confidence alias.
  const bbox = normalizeDetection({ label: 'cup', confidence: 0.5, x: 100, y: 50, w: 40, h: 20, cx: 120, cy: 60 });
  assert.equal(bbox.score, 0.5);
  assert.equal(bbox.left, 100);
  assert.equal(bbox.top, 50);
  assert.equal(bbox.width, 40);
  assert.equal(bbox.height, 20);
  assert.equal(bbox.cx, 120);
  assert.equal(bbox.cy, 60);

  // Top-left x/y with full width/height names inferred via cx/cy consistency.
  const topLeft = normalizeDetection({ label: 'box', x: 100, y: 50, width: 40, height: 20, cx: 120, cy: 60 });
  assert.equal(topLeft.left, 100);
  assert.equal(topLeft.top, 50);
  assert.equal(topLeft.cx, 120);
  assert.equal(topLeft.cy, 60);

  // Center x/y with explicit cx/cy stays center-origin.
  const center = normalizeDetection({ label: 'box', x: 120, y: 60, width: 40, height: 20, cx: 120, cy: 60 });
  assert.equal(center.left, 100);
  assert.equal(center.top, 50);
  assert.equal(center.cx, 120);
  assert.equal(center.cy, 60);

  // Landed backend contract (6de1669): x/y == cx/cy == bbox center, plus w/h aliases.
  const backend = normalizeDetection({
    label: 'bottle', score: 0.92, x: 180, y: 140, width: 200, height: 160, w: 200, h: 160, cx: 180, cy: 140,
  });
  assert.equal(backend.left, 80);
  assert.equal(backend.top, 60);
  assert.equal(backend.width, 200);
  assert.equal(backend.height, 160);
  assert.equal(backend.cx, 180);
  assert.equal(backend.cy, 140);

  // Missing/invalid fields never produce NaN coordinates.
  const broken = normalizeDetection({ x: Number.NaN, y: 'oops', width: -10, height: undefined });
  assert.equal(broken.label, 'unknown');
  assert.equal(broken.score, 0);
  assert.equal(broken.width, 0);
  assert.equal(broken.height, 0);
  assert.equal(broken.cx, 0);
  assert.equal(broken.cy, 0);
});

test('vision_debug: fitImageRect preserves aspect ratio, centers, and guards bad sizes', () => {
  const landscape = fitImageRect(1200, 800, 640, 480);
  assert.ok(Math.abs(landscape.scale - 800 / 480) < 1e-9);
  assert.ok(Math.abs(landscape.width - 3200 / 3) < 1e-6);
  assert.equal(landscape.height, 800);
  assert.ok(Math.abs(landscape.x - 200 / 3) < 1e-6);
  assert.equal(landscape.y, 0);

  const portrait = fitImageRect(1200, 800, 480, 640);
  assert.equal(portrait.scale, 1.25);
  assert.equal(portrait.width, 600);
  assert.equal(portrait.height, 800);
  assert.equal(portrait.x, 300);
  assert.equal(portrait.y, 0);

  // Letterbox along both axes is impossible for a single image; the fit touches one axis.
  assert.equal(portrait.width / portrait.height, 480 / 640);
  assert.deepEqual(fitImageRect(0, 800, 640, 480), { x: 0, y: 0, width: 0, height: 0, scale: 0 });
  assert.deepEqual(fitImageRect(1200, 800, 0, 480), { x: 0, y: 0, width: 0, height: 0, scale: 0 });
  assert.deepEqual(fitImageRect(Number.NaN, 800, 640, 480), { x: 0, y: 0, width: 0, height: 0, scale: 0 });
});

test('vision_debug: box-to-overlay mapping and center point scale with the fitted image rect', () => {
  const image = { width: 640, height: 480 };
  const detection = { label: 'bottle', score: 0.9, x: 320, y: 240, width: 100, height: 80 };
  const normalized = normalizeDetection(detection);
  assert.deepEqual(computeCenter(normalized), { cx: 320, cy: 240 });

  const rect = fitImageRect(1280, 720, image.width, image.height);
  assert.equal(rect.scale, 1.5);
  assert.equal(rect.x, 160);
  assert.equal(rect.y, 0);

  const mapped = mapBoxToOverlay(normalized, image, rect);
  assert.equal(mapped.left, 160 + 270 * 1.5);
  assert.equal(mapped.top, 200 * 1.5);
  assert.equal(mapped.width, 150);
  assert.equal(mapped.height, 120);
  assert.equal(mapped.cx, mapped.left + mapped.width / 2);
  assert.equal(mapped.cy, mapped.top + mapped.height / 2);
  // The mapped center must coincide with the scaled source center.
  assert.ok(Math.abs(mapped.cx - (rect.x + 320 * rect.scale)) < 1e-9);
  assert.ok(Math.abs(mapped.cy - (rect.y + 240 * rect.scale)) < 1e-9);

  // On resize to a smaller viewport the same detection maps to a proportionally smaller overlay.
  const smallRect = fitImageRect(640, 480, image.width, image.height);
  const smallMapped = mapBoxToOverlay(normalized, image, smallRect);
  assert.equal(smallMapped.left, 270);
  assert.equal(smallMapped.top, 200);
  assert.equal(smallMapped.width, 100);
  assert.equal(smallMapped.height, 80);
  assert.deepEqual(computeCenter(smallMapped), { cx: 320, cy: 240 });

  // Vertical letterbox (stage narrower than the image): rect.y must be included once, not twice.
  const tallRect = fitImageRect(600, 800, image.width, image.height);
  assert.equal(tallRect.scale, 600 / 640);
  assert.equal(tallRect.x, 0);
  assert.equal(tallRect.y, (800 - 450) / 2);
  const tallMapped = mapBoxToOverlay(normalized, image, tallRect);
  assert.ok(Math.abs(tallMapped.left - 270 * (600 / 640)) < 1e-9);
  assert.ok(Math.abs(tallMapped.top - (tallRect.y + 200 * (600 / 640))) < 1e-9);
  assert.ok(Math.abs(tallMapped.cx - (tallRect.x + 320 * tallRect.scale)) < 1e-9);
  assert.ok(Math.abs(tallMapped.cy - (tallRect.y + 240 * tallRect.scale)) < 1e-9);
  assert.equal(tallMapped.cx, tallMapped.left + tallMapped.width / 2);
  assert.equal(tallMapped.cy, tallMapped.top + tallMapped.height / 2);
});

test('vision_debug: resolveVisionState distinguishes live, stale, empty, stopped and disconnected', () => {
  assert.equal(resolveVisionState(null).kind, 'no-image');
  assert.equal(resolveVisionState(null).showImage, false);

  const stopped = resolveVisionState({ monitor: false, has_frame: true, width: 640, height: 480 });
  assert.equal(stopped.kind, 'no-monitor');
  assert.equal(stopped.showImage, false);

  const waiting = resolveVisionState({ monitor: true, has_frame: false });
  assert.equal(waiting.kind, 'no-image');
  assert.equal(waiting.label, '映像待ち');
  assert.equal(waiting.showImage, false);

  const live = resolveVisionState({ monitor: true, has_frame: true, stale: false, frame_age_ms: 40 });
  assert.equal(live.kind, 'live');
  assert.equal(live.showImage, true);

  const staleFlag = resolveVisionState({ monitor: true, has_frame: true, stale: true, frame_age_ms: 100 });
  assert.equal(staleFlag.kind, 'stale');
  assert.equal(staleFlag.showImage, true);

  const oldFrame = resolveVisionState({ monitor: true, has_frame: true, stale: false, frame_age_ms: 5000 });
  assert.equal(oldFrame.kind, 'stale');

  // Server unreachable for too long after the last good status must become stale.
  const lostServer = resolveVisionState(
    { monitor: true, has_frame: true, stale: false, frame_age_ms: 100 },
    { nowMs: 10000, lastReceivedAt: 7000, staleAfterMs: 2500 },
  );
  assert.equal(lostServer.kind, 'stale');

  // Server-provided stale_after_ms drives the freshness threshold when present.
  const serverThreshold = resolveVisionState({
    monitor: true, has_frame: true, stale: false, stale_after_ms: 6000, frame_age_ms: 4000,
  });
  assert.equal(serverThreshold.kind, 'live');
  const serverThresholdStale = resolveVisionState({
    monitor: true, has_frame: true, stale: false, stale_after_ms: 1000, frame_age_ms: 4000,
  });
  assert.equal(serverThresholdStale.kind, 'stale');
});

test('vision_debug: buildVisionOverlay maps boxes and centers and hides geometry when empty', () => {
  const status = {
    monitor: true,
    has_frame: true,
    stale: false,
    width: 640,
    height: 480,
    detections: [
      { label: 'bottle', score: 0.9, x: 320, y: 240, width: 100, height: 80 },
      { label: 'cup', confidence: 0.6, x: 40, y: 30, w: 80, h: 60, cx: 80, cy: 60 },
    ],
  };
  const model = buildVisionOverlay(status, { width: 1280, height: 720 });
  assert.equal(model.visible, true);
  assert.equal(model.rect.scale, 1.5);
  assert.equal(model.boxes.length, 2);
  assert.equal(model.boxes[0].cx, 160 + 320 * 1.5);
  assert.equal(model.boxes[0].cy, 0 + 240 * 1.5);
  assert.equal(model.boxes[1].left, 160 + 40 * 1.5);
  assert.equal(model.boxes[1].top, 30 * 1.5);
  assert.equal(model.boxes[1].cx, model.boxes[1].left + model.boxes[1].width / 2);
  assert.equal(model.boxes[1].cy, model.boxes[1].top + model.boxes[1].height / 2);
  for (const box of model.boxes) {
    assert.equal(box.cx, box.left + box.width / 2);
    assert.equal(box.cy, box.top + box.height / 2);
  }

  const noFrame = buildVisionOverlay({ monitor: true, has_frame: false }, { width: 1280, height: 720 });
  assert.equal(noFrame.visible, false);
  assert.deepEqual(noFrame.boxes, []);
  assert.equal(noFrame.state.kind, 'no-image');

  const noViewport = buildVisionOverlay(status, { width: 0, height: 0 });
  assert.equal(noViewport.visible, false);
  assert.deepEqual(noViewport.boxes, []);

  // Vertical letterbox: 640x480 image inside 600x800 stage has y offset 175; boxes/centers shift by it once.
  const tall = buildVisionOverlay(status, { width: 600, height: 800 });
  assert.equal(tall.rect.x, 0);
  assert.equal(tall.rect.y, 175);
  const scale = 600 / 640;
  assert.equal(tall.boxes[0].left, 270 * scale);
  assert.equal(tall.boxes[0].top, 175 + 200 * scale);
  assert.equal(tall.boxes[0].cx, 320 * scale);
  assert.equal(tall.boxes[0].cy, 175 + 240 * scale);
  assert.equal(tall.boxes[0].cx, tall.boxes[0].left + tall.boxes[0].width / 2);
  assert.equal(tall.boxes[0].cy, tall.boxes[0].top + tall.boxes[0].height / 2);
});

test('vision_debug: panel renders scaled overlay boxes and center markers, handles resize, stale, empty, and stream error', async () => {
  const prevSetInterval = globalThis.setInterval;
  const prevClearInterval = globalThis.clearInterval;
  const prevSetTimeout = globalThis.setTimeout;
  const prevClearTimeout = globalThis.clearTimeout;
  const intervals = new Map();
  const timeouts = new Map();
  let nextId = 1;
  globalThis.setInterval = (fn) => {
    const id = nextId++;
    intervals.set(id, fn);
    return id;
  };
  globalThis.clearInterval = (id) => intervals.delete(id);
  globalThis.setTimeout = (fn) => {
    const id = nextId++;
    timeouts.set(id, fn);
    return id;
  };
  globalThis.clearTimeout = (id) => timeouts.delete(id);

  const stageEl = Object.assign(createFakeElement('div'), { clientWidth: 1280, clientHeight: 720 });
  const rootEl = createFakeElement('section');
  const frameEl = createFakeElement('div');
  const imageEl = createFakeElement('img');
  const overlayEl = createFakeElement('div');
  const emptyEl = createFakeElement('div');
  const staleBannerEl = createFakeElement('div');
  const badgeEl = createFakeElement('span');
  const statuses = [];
  let nextStatus = {
    monitor: true,
    has_frame: true,
    stale: false,
    fps: 12.5,
    frame_age_ms: 40,
    detection_age_ms: 90,
    width: 640,
    height: 480,
    frame_id: 'camera',
    detection_count: 2,
    stream_url: '/api/vision.mjpg',
    detections: [
      { label: 'bottle', score: 0.9, x: 320, y: 240, width: 100, height: 80 },
      { label: 'cup', confidence: 0.6, x: 40, y: 30, w: 80, h: 60, cx: 80, cy: 60 },
    ],
  };
  try {
    const panel = createVisionDebug({
      rootEl,
      stageEl,
      frameEl,
      imageEl,
      overlayEl,
      emptyEl,
      emptyTitleEl: createFakeElement('p'),
      emptyDetailEl: createFakeElement('p'),
      staleBannerEl,
      badgeEl,
      metaEl: createFakeElement('span'),
      countEl: createFakeElement('span'),
      fpsEl: createFakeElement('span'),
      ageEl: createFakeElement('span'),
      resEl: createFakeElement('span'),
      toggleEl: createFakeElement('button'),
      openButtonEl: createFakeElement('button'),
      closeButtonEl: createFakeElement('button'),
      createElement: (tag) => createFakeElement(tag),
      fetchStatus: async () => {
        statuses.push(nextStatus);
        return nextStatus;
      },
    });

    panel.open();
    await panel.poll();
    assert.equal(panel.isOpen(), true);
    assert.equal(rootEl.hidden, false);
    assert.equal(frameEl.hidden, false);
    assert.equal(emptyEl.hidden, true);
    assert.equal(staleBannerEl.hidden, true);
    assert.equal(badgeEl.textContent, '受信中');
    assert.ok(imageEl.src.startsWith('/api/vision.mjpg?debug='));
    assert.equal(overlayEl.children.length, 2);

    const firstBox = overlayEl.children[0];
    // 1280x720 stage with 640x480 image -> scale 1.5, x offset 160.
    assert.equal(firstBox.style.left, `${160 + 270 * 1.5}px`);
    assert.equal(firstBox.style.top, `${200 * 1.5}px`);
    assert.equal(firstBox.style.width, `${100 * 1.5}px`);
    assert.equal(firstBox.style.height, `${80 * 1.5}px`);
    assert.equal(firstBox.dataset.label, 'bottle');
    const center = firstBox.children[1];
    assert.equal(center.className, 'vdbg-center');
    // Center marker sits at the geometric center of its box.
    assert.equal(center.style.left, `${(100 * 1.5) / 2}px`);
    assert.equal(center.style.top, `${(80 * 1.5) / 2}px`);
    assert.equal(firstBox.children[0].textContent, 'bottle 90%');

    // Resize: changing the stage dimensions recomputes the fitted rect and overlay coordinates.
    stageEl.clientWidth = 640;
    stageEl.clientHeight = 480;
    panel.relayout();
    assert.equal(overlayEl.children.length, 2);
    assert.equal(overlayEl.children[0].style.left, '270px');
    assert.equal(overlayEl.children[0].style.top, '200px');
    assert.equal(overlayEl.children[0].style.width, '100px');
    assert.equal(overlayEl.children[0].style.height, '80px');
    // Frame placement and overlay coordinates share stage space: frame gets the letterbox offset
    // while the overlay box keeps the stage-space coordinate including that offset exactly once.
    assert.equal(frameEl.style.left, '0px');
    assert.equal(frameEl.style.top, '0px');
    assert.equal(frameEl.style.width, '640px');
    assert.equal(frameEl.style.height, '480px');

    // Vertical letterbox resize: 600x800 stage -> image 600x450 at y=175.
    stageEl.clientWidth = 600;
    stageEl.clientHeight = 800;
    panel.relayout();
    assert.equal(frameEl.style.left, '0px');
    assert.equal(frameEl.style.top, '175px');
    assert.equal(frameEl.style.width, '600px');
    assert.equal(frameEl.style.height, '450px');
    assert.ok(Math.abs(parseFloat(overlayEl.children[0].style.left) - 270 * (600 / 640)) < 1e-6);
    assert.ok(Math.abs(parseFloat(overlayEl.children[0].style.top) - (175 + 200 * (600 / 640))) < 1e-6);
    assert.ok(Math.abs(parseFloat(overlayEl.children[0].style.width) - 100 * (600 / 640)) < 1e-6);
    assert.ok(Math.abs(parseFloat(overlayEl.children[0].style.height) - 80 * (600 / 640)) < 1e-6);
    // Restore 640x480 for the stale/empty checks below.
    stageEl.clientWidth = 640;
    stageEl.clientHeight = 480;
    panel.relayout();

    // Stale status shows the banner and dims the frame.
    nextStatus = {
      monitor: true,
      has_frame: true,
      stale: true,
      frame_age_ms: 9000,
      width: 640,
      height: 480,
      detections: [],
    };
    await panel.poll();
    assert.equal(staleBannerEl.hidden, false);
    assert.match(staleBannerEl.textContent, /映像が古い/);
    assert.equal(frameEl.classList.contains('is-stale'), true);
    assert.equal(badgeEl.textContent, '古い');
    assert.equal(overlayEl.children.length, 0);

    // Empty/no-image state hides the frame and clears the overlay.
    nextStatus = { monitor: true, has_frame: false, stale: false, width: null, height: null, detections: [] };
    await panel.poll();
    assert.equal(frameEl.hidden, true);
    assert.equal(emptyEl.hidden, false);
    assert.equal(staleBannerEl.hidden, true);
    assert.equal(badgeEl.textContent, '映像待ち');
    assert.equal(overlayEl.children.length, 0);

    // Stream error drops the source and retries via a timer.
    nextStatus = {
      monitor: true,
      has_frame: true,
      stale: false,
      frame_age_ms: 30,
      width: 640,
      height: 480,
      detections: [{ label: 'bottle', score: 0.9, x: 320, y: 240, width: 100, height: 80 }],
    };
    await panel.poll();
    assert.ok(imageEl.src.startsWith('/api/vision.mjpg?debug='));
    imageEl.dispatch('error');
    assert.equal(imageEl.src, '');
    assert.equal(imageEl.hidden, true);
    assert.equal(timeouts.size, 1);

    panel.close();
    assert.equal(panel.isOpen(), false);
    assert.equal(rootEl.hidden, true);
    assert.equal(intervals.size, 0);
    assert.equal(timeouts.size, 0);
    assert.equal(overlayEl.children.length, 0);
  } finally {
    globalThis.setInterval = prevSetInterval;
    globalThis.clearInterval = prevClearInterval;
    globalThis.setTimeout = prevSetTimeout;
    globalThis.clearTimeout = prevClearTimeout;
  }
});

test('map_view: rejects invalid metadata and culls off-screen waypoints cleanly', async () => {
  const prevWin = globalThis.window;
  const prevDoc = globalThis.document;
  const prevRaf = globalThis.requestAnimationFrame;
  const prevStyle = globalThis.getComputedStyle;
  const prevRO = globalThis.ResizeObserver;

  const drawnTexts = [];
  const ctx = {
    setTransform() {},
    clearRect() {},
    save() {},
    restore() {},
    beginPath() {},
    moveTo() {},
    lineTo() {},
    arc() {},
    rect() {},
    closePath() {},
    stroke() {},
    fill() {},
    drawImage() {},
    translate() {},
    rotate() {},
    setLineDash() {},
    strokeText() {},
    fillText(t) { drawnTexts.push(t); },
    fillRect() {},
  };

  const canvas = Object.assign(createFakeElement('canvas'), {
    width: 400,
    height: 300,
    getContext: () => ctx,
    getBoundingClientRect: () => ({ width: 400, height: 300, left: 0, top: 0 }),
    setPointerCapture() { throw new Error('synthetic pointer'); },
  });
  canvas.parentElement = {
    getBoundingClientRect: () => ({ width: 400, height: 300 }),
  };

  const rafQueue = [];
  globalThis.window = { devicePixelRatio: 1, addEventListener() {} };
  globalThis.document = {
    documentElement: {},
    createElement: (tag) => {
      if (tag === 'canvas') {
        return {
          width: 0,
          height: 0,
          getContext: () => ({
            drawImage() {},
            getImageData: () => ({ data: new Uint8ClampedArray(100 * 100 * 4) }),
            putImageData() {},
          }),
        };
      }
      return createFakeElement(tag);
    },
  };
  globalThis.getComputedStyle = () => ({ getPropertyValue: () => '#111' });
  globalThis.ResizeObserver = undefined;
  globalThis.requestAnimationFrame = (fn) => {
    rafQueue.push(fn);
    return rafQueue.length;
  };

  try {
    const { createMapView } = await import('../webui/js/map_view.js');
    const view = createMapView({
      canvas,
      stage: canvas.parentElement,
      onPlace() {},
      onPose() {},
      onSelectWaypoint() {},
      onNotice() {},
      onCursor() {},
      onZoom() {},
      onFollowChange() {},
      onDisplayPose() {},
    });

    // Invalid metadata must be ignored
    view.setMapMeta({ width: 0, height: 100, resolution: 0.05, origin: { x: 0, y: 0 } });
    assert.equal(view.contains(2.5, 2.5), false);
    view.setMapMeta({ width: 100, height: 100, resolution: Number.NaN, origin: { x: 0, y: 0 } });
    assert.equal(view.contains(2.5, 2.5), false);

    // Valid metadata + image
    view.setMapMeta({ width: 100, height: 100, resolution: 0.05, origin: { x: 0, y: 0 } });
    view.setImage({ width: 100, height: 100 });
    assert.equal(view.contains(2.5, 2.5), true);
    assert.equal(view.hasMap(), true);

    // One on-screen waypoint, one far off-screen waypoint
    view.setWaypoints([
      { x: 2.5, y: 2.5, yaw: 0, stop: true },
      { x: 500, y: 500, yaw: 0, stop: true },
    ]);
    drawnTexts.length = 0;
    while (rafQueue.length > 0) rafQueue.shift()();
    assert.ok(drawnTexts.includes('1'));
    assert.ok(!drawnTexts.includes('2'));

    // Synthetic pointerdown with throwing setPointerCapture must not throw
    assert.doesNotThrow(() => {
      canvas.dispatch('pointerdown', { button: 0, clientX: 50, clientY: 50, pointerId: 99 });
    });
  } finally {
    globalThis.window = prevWin;
    globalThis.document = prevDoc;
    globalThis.requestAnimationFrame = prevRaf;
    globalThis.getComputedStyle = prevStyle;
    globalThis.ResizeObserver = prevRO;
  }
});

const ARM_GEOMETRY = {
  z0: 0.131,
  l1: 0.286,
  l2: 0.2805,
  l3: 0.1172,
  limits: [[-2.5, 2.5], [-1.57, 1.85], [-2.6, 2.6], [-2.6, 2.6]],
  gripper_min_m: 0,
  gripper_max_m: 0.04,
};

test('arm kinematics fixed-J4 IK round-trips forward kinematics', () => {
  const source = [0.35, 0.55, -0.45, 0.25];
  const fk = forwardKinematics(ARM_GEOMETRY, source);
  const target = [fk.x, fk.y, fk.z];
  assert.equal(insideWorkspace(ARM_GEOMETRY, target), true);
  const solved = solvePositionIkFixedJ4(ARM_GEOMETRY, target, source[3], [0.3, 0.5, -0.4, 0.2]);
  assert.ok(solved);
  assert.ok(Math.abs(solved[3] - source[3]) < 1e-9);
  const out = forwardKinematics(ARM_GEOMETRY, solved);
  assert.ok(Math.hypot(out.x - target[0], out.y - target[1], out.z - target[2]) < 2e-4);
  for (let i = 0; i < 4; i += 1) {
    assert.ok(solved[i] >= ARM_GEOMETRY.limits[i][0] - 1e-6);
    assert.ok(solved[i] <= ARM_GEOMETRY.limits[i][1] + 1e-6);
  }
});

test('arm kinematics rejects unreachable targets and clamps workspace', () => {
  const ref = [0, 0.3, 0.3, 0];
  assert.equal(solvePositionIkFixedJ4(ARM_GEOMETRY, [1.5, 0, 0.4], 0, ref), null);
  assert.equal(solvePositionIkFixedJ4(ARM_GEOMETRY, [0.3, 0, 0.3], 4.0, ref), null);
  assert.equal(insideWorkspace(ARM_GEOMETRY, [1.5, 0, 0.4]), false);
  const clamped = clampToWorkspace(ARM_GEOMETRY, [2, -2, 3]);
  assert.equal(insideWorkspace(ARM_GEOMETRY, clamped), true);
  const maxX = ARM_GEOMETRY.workspace?.max_x ?? ARM_GEOMETRY.l1 + ARM_GEOMETRY.l2 + ARM_GEOMETRY.l3;
  assert.ok(clamped[0] <= maxX);
});

test('arm kinematics gripper clamp and joint point layout', () => {
  assert.equal(clampGripper(ARM_GEOMETRY, -1), 0);
  assert.equal(clampGripper(ARM_GEOMETRY, 0.5), 0.04);
  assert.ok(Math.abs(clampGripper(ARM_GEOMETRY, 0.02) - 0.02) < 1e-12);
  const points = armJointPositions(ARM_GEOMETRY, [0, 0, 0, 0]);
  assert.equal(points.points.length, 4);
  assert.ok(Math.abs(points.points[3][2] - (ARM_GEOMETRY.z0 + ARM_GEOMETRY.l1 + ARM_GEOMETRY.l2 + ARM_GEOMETRY.l3)) < 1e-9);
});

test('motion_kit: bezier-easing curves stay monotonic on [0, 1] and tokenizeNumberFlow isolates digits', async () => {
  const { EASE, tokenizeNumberFlow, renderNumberFlow } = await import('../webui/js/motion_kit.js');
  for (const fn of [EASE.swiss, EASE.settle, EASE.press]) {
    assert.equal(fn(0), 0);
    assert.equal(fn(1), 1);
    let prev = 0;
    for (let i = 1; i <= 20; i += 1) {
      const val = fn(i / 20);
      assert.ok(val >= prev && val <= 1, `non-monotonic easing at ${i / 20}: ${val} < ${prev}`);
      prev = val;
    }
  }
  const tokens = tokenizeNumberFlow('-12.4 m/s');
  assert.equal(tokens.filter((t) => t.isDigit).map((t) => t.ch).join(''), '124');
  assert.equal(tokens.filter((t) => !t.isDigit).map((t) => t.ch).join(''), '-. m/s');

  const stub = { textContent: '' };
  renderNumberFlow(stub, '0.35 m/s');
  assert.equal(stub.textContent, '0.35 m/s');
});
