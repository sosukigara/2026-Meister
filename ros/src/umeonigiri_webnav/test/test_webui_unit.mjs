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
      for (const fn of (listeners.get(type) || [])) {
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

test('vision_panel: starts MJPEG stream when detection_image publisher is active even before has_frame is true', async () => {
  const prevDoc = globalThis.document;
  const prevWin = globalThis.window;
  const prevFetch = globalThis.fetch;

  globalThis.window = { addEventListener() {} };
  globalThis.document = {
    readyState: 'complete',
    hidden: false,
    addEventListener() {},
    createElement: (tag) => createFakeElement(tag),
  };
  globalThis.fetch = async () => ({
    ok: true,
    status: 200,
    json: async () => ({
      monitor: true,
      has_frame: false,
      stale: false,
      fps: 0,
      frame_age_ms: null,
      width: 0,
      height: 0,
      detection_count: 2,
      detections: [{ label: 'cup', score: 0.91, width: 80, height: 60 }],
      publishers: { detection_image: 1, detections: 1 },
    }),
  });

  try {
    const { createVisionPanel } = await import('../webui/js/vision_panel.js');
    const imageEl = createFakeElement('img');
    const emptyEl = createFakeElement('div');
    const expandEl = createFakeElement('button');
    const panel = createVisionPanel({
      stageEl: createFakeElement('div'),
      imageEl,
      emptyEl,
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
      expandEl,
      dialogEl: createFakeElement('dialog'),
      dialogImgEl: createFakeElement('img'),
      dialogCloseEl: createFakeElement('button'),
      onState() {},
      onNotice() {},
    });

    await panel.poll();
    assert.ok(imageEl.src.startsWith('/api/vision.mjpg?t='));
    assert.equal(expandEl.disabled, false);

    // First frame load hides the waiting overlay immediately before next poll.
    imageEl.naturalWidth = 640;
    imageEl.dispatch('load');
    assert.equal(emptyEl.hidden, true);
  } finally {
    globalThis.document = prevDoc;
    globalThis.window = prevWin;
    globalThis.fetch = prevFetch;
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

// ---------------------------------------------------------------------------
// affectUI-aligned primitives (theme, notification stack, progress steps,
// working pill, decision inbox, command card, empty state).
// ---------------------------------------------------------------------------

function createDomNode(tag = 'div') {
  const listeners = new Map();
  const attrs = new Map();
  const classes = new Set();
  const node = {
    tagName: tag.toUpperCase(),
    id: '',
    type: '',
    dataset: {},
    style: { setProperty(k, v) { this[k] = v; } },
    textContent: '',
    value: '',
    checked: false,
    disabled: false,
    hidden: false,
    open: false,
    children: [],
    parentNode: null,
    classList: {
      add: (c) => classes.add(c),
      remove: (c) => classes.delete(c),
      toggle: (c, force) => (force === undefined
        ? (classes.has(c) ? classes.delete(c) : classes.add(c))
        : (force ? classes.add(c) : classes.delete(c))),
      contains: (c) => classes.has(c),
    },
    get className() { return [...classes].join(' '); },
    set className(v) {
      classes.clear();
      String(v).split(/\s+/).filter(Boolean).forEach((c) => classes.add(c));
    },
    addEventListener(type, fn) {
      if (!listeners.has(type)) listeners.set(type, new Set());
      listeners.get(type).add(fn);
    },
    removeEventListener(type, fn) {
      listeners.get(type)?.delete(fn);
    },
    dispatch(type, event = {}) {
      for (const fn of (listeners.get(type) || [])) {
        fn({ target: node, preventDefault() {}, ...event });
      }
    },
    setAttribute(k, v) { attrs.set(k, String(v)); },
    getAttribute(k) { return attrs.has(k) ? attrs.get(k) : null; },
    hasAttribute(k) { return attrs.has(k); },
    removeAttribute(k) { attrs.delete(k); },
    append(...nodes) { for (const n of nodes) node.appendChild(n); },
    appendChild(child) { child.parentNode = node; node.children.push(child); return child; },
    replaceChildren(...nodes) { node.children = []; node.append(...nodes); },
    remove() {
      if (!node.parentNode) return;
      const idx = node.parentNode.children.indexOf(node);
      if (idx >= 0) node.parentNode.children.splice(idx, 1);
      node.parentNode = null;
    },
    querySelectorAll() { return []; },
    querySelector() { return null; },
    focus() {},
    blur() {},
    click() { node.dispatch('click'); },
    showModal() { node.open = true; },
    close() {
      if (!node.open) return;
      node.open = false;
      node.dispatch('close');
    },
  };
  return node;
}

function findChild(node, className) {
  return (node?.children || []).find((child) => String(child.className).split(/\s+/).includes(className));
}

test('theme: resolveTheme and readThemePref normalize invalid prefs and storage failures', async () => {
  const { resolveTheme, readThemePref } = await import('../webui/js/theme.js');
  assert.equal(resolveTheme('system', true), 'dark');
  assert.equal(resolveTheme('system', false), 'light');
  assert.equal(resolveTheme('light', true), 'light');
  assert.equal(resolveTheme('dark', false), 'dark');
  assert.equal(resolveTheme('bogus', true), 'dark');
  assert.equal(resolveTheme(undefined, false), 'light');

  assert.equal(readThemePref({ getItem: () => null }), 'system');
  assert.equal(readThemePref({ getItem: () => 'dark' }), 'dark');
  assert.equal(readThemePref({ getItem: () => 'neon' }), 'system');
  assert.equal(readThemePref({ getItem: () => { throw new Error('blocked'); } }), 'system');
  assert.equal(readThemePref(undefined), 'system');
  assert.equal(readThemePref({}), 'system');
});

test('theme: applyTheme sets data-theme, colorScheme, theme-color meta, and persists', async () => {
  const prevDoc = globalThis.document;
  const root = createDomNode('html');
  const meta = createDomNode('meta');
  globalThis.document = {
    documentElement: root,
    querySelector: (sel) => (sel === 'meta[name="theme-color"]' ? meta : null),
    createElement: (t) => createDomNode(t),
  };
  const store = new Map();
  const storage = {
    setItem: (k, v) => store.set(k, String(v)),
    getItem: (k) => (store.has(k) ? store.get(k) : null),
  };
  try {
    const { applyTheme, THEME_STORAGE_KEY } = await import('../webui/js/theme.js');
    const dark = applyTheme('dark', { storage, matchMedia: () => ({ matches: false }) });
    assert.deepEqual(dark, { pref: 'dark', resolved: 'dark' });
    assert.equal(root.dataset.theme, 'dark');
    assert.equal(root.style.colorScheme, 'dark');
    assert.equal(store.get(THEME_STORAGE_KEY), 'dark');
    assert.equal(meta.getAttribute('content'), '#0f0f0e');

    const sys = applyTheme('system', { storage, matchMedia: () => ({ matches: false }) });
    assert.deepEqual(sys, { pref: 'system', resolved: 'light' });
    assert.equal(root.dataset.theme, 'light');
    assert.equal(meta.getAttribute('content'), '#f2f2f0');

    // Explicit light wins over OS dark
    const explicit = applyTheme('light', { storage, matchMedia: () => ({ matches: true }) });
    assert.deepEqual(explicit, { pref: 'light', resolved: 'light' });
    assert.equal(root.dataset.theme, 'light');

    // Storage that throws must not block application
    const throwing = { setItem: () => { throw new Error('quota'); } };
    const forced = applyTheme('dark', { storage: throwing, matchMedia: () => ({ matches: false }) });
    assert.equal(forced.resolved, 'dark');
    assert.equal(root.dataset.theme, 'dark');

    // Unknown pref normalizes to system
    const unknown = applyTheme('neon', { storage, matchMedia: () => ({ matches: true }) });
    assert.deepEqual(unknown, { pref: 'system', resolved: 'dark' });
    assert.equal(store.get(THEME_STORAGE_KEY), 'system');
  } finally {
    globalThis.document = prevDoc;
  }
});

test('theme: initTheme cycles, persists, reacts to system changes while system, and disposes', async () => {
  const prevDoc = globalThis.document;
  const prevWin = globalThis.window;
  const root = createDomNode('html');
  const meta = createDomNode('meta');
  globalThis.document = {
    documentElement: root,
    querySelector: () => meta,
    createElement: (t) => createDomNode(t),
  };
  const events = [];
  globalThis.window = {
    addEventListener() {},
    removeEventListener() {},
    dispatchEvent(ev) { events.push(ev); return true; },
  };
  const store = new Map();
  const storage = {
    setItem: (k, v) => store.set(k, String(v)),
    getItem: (k) => (store.has(k) ? store.get(k) : null),
  };
  const listeners = new Set();
  const mql = {
    matches: false,
    addEventListener(type, fn) { if (type === 'change') listeners.add(fn); },
    removeEventListener(type, fn) { if (type === 'change') listeners.delete(fn); },
  };
  try {
    const { initTheme, THEME_STORAGE_KEY } = await import('../webui/js/theme.js');
    const theme = initTheme({ root, storage, matchMedia: () => mql });
    assert.equal(theme.getPref(), 'system');
    assert.equal(theme.getResolved(), 'light');
    assert.equal(root.dataset.theme, 'light');
    assert.equal(listeners.size, 1);

    assert.deepEqual(theme.cycle(), { pref: 'light', resolved: 'light' });
    assert.equal(store.get(THEME_STORAGE_KEY), 'light');
    assert.equal(events.at(-1)?.type, 'meister:themechange');
    assert.deepEqual(events.at(-1).detail, { pref: 'light', resolved: 'light' });

    assert.deepEqual(theme.cycle(), { pref: 'dark', resolved: 'dark' });
    assert.equal(root.dataset.theme, 'dark');
    assert.deepEqual(theme.cycle(), { pref: 'system', resolved: 'light' });

    // System change while pref === system re-applies and dispatches
    const before = events.length;
    mql.matches = true;
    for (const fn of listeners) fn({ matches: true });
    assert.equal(theme.getResolved(), 'dark');
    assert.equal(events.length, before + 1);
    assert.deepEqual(events.at(-1).detail, { pref: 'system', resolved: 'dark' });

    // Explicit preference ignores OS scheme changes
    theme.setPref('light');
    const afterSet = events.length;
    mql.matches = false;
    for (const fn of listeners) fn({ matches: false });
    assert.equal(theme.getResolved(), 'light');
    assert.equal(events.length, afterSet);

    // setPref with unknown value normalizes to system
    assert.deepEqual(theme.setPref('neon'), { pref: 'system', resolved: 'light' });

    theme.dispose();
    assert.equal(listeners.size, 0);
  } finally {
    globalThis.document = prevDoc;
    globalThis.window = prevWin;
  }
});

test('theme: isDarkTheme reads data-theme and onThemeChange subscribes/unsubscribes', async () => {
  const prevDoc = globalThis.document;
  const prevWin = globalThis.window;
  const root = createDomNode('html');
  globalThis.document = { documentElement: root, querySelector: () => null };
  const listeners = new Map();
  globalThis.window = {
    addEventListener(type, fn) {
      if (!listeners.has(type)) listeners.set(type, new Set());
      listeners.get(type).add(fn);
    },
    removeEventListener(type, fn) { listeners.get(type)?.delete(fn); },
  };
  try {
    const { isDarkTheme, onThemeChange } = await import('../webui/js/theme.js');
    assert.equal(isDarkTheme(), false);
    root.dataset.theme = 'dark';
    assert.equal(isDarkTheme(), true);
    root.dataset.theme = 'light';
    assert.equal(isDarkTheme(), false);

    const seen = [];
    const unsub = onThemeChange((detail) => seen.push(detail));
    assert.equal(listeners.get('meister:themechange').size, 1);
    for (const fn of listeners.get('meister:themechange')) {
      fn({ detail: { pref: 'dark', resolved: 'dark' } });
    }
    assert.deepEqual(seen, [{ pref: 'dark', resolved: 'dark' }]);
    unsub();
    assert.equal(listeners.get('meister:themechange').size, 0);
  } finally {
    globalThis.document = prevDoc;
    globalThis.window = prevWin;
  }
});

test('notification_stack: caps visible notices, re-indexes a11y, pauses, actions once, clears', async () => {
  const prevDoc = globalThis.document;
  const prevSetTimeout = globalThis.setTimeout;
  const prevClearTimeout = globalThis.clearTimeout;
  let nextId = 1;
  const timers = new Map();
  globalThis.setTimeout = (fn, ms) => {
    const id = nextId++;
    timers.set(id, { fn, ms });
    return id;
  };
  globalThis.clearTimeout = (id) => { timers.delete(id); };
  globalThis.document = { createElement: (t) => createDomNode(t) };
  const container = createDomNode('div');
  try {
    const { createNotificationStack } = await import('../webui/js/notification_stack.js');
    const stack = createNotificationStack({ containerEl: container, maxVisible: 3, toastMs: 4200, undoMs: 9000 });

    stack.push('info', 'one');
    stack.push('ok', 'two');
    stack.push('warn', 'three');
    assert.equal(stack.size(), 3);
    assert.equal(container.children.length, 3);
    assert.equal(timers.size, 3);

    stack.push('error', 'four');
    assert.equal(stack.size(), 3);
    assert.equal(container.children.length, 3);
    assert.equal(timers.size, 3);
    // Oldest notice dropped
    assert.equal(container.children[0].children[0].textContent, 'two');

    // Front (newest) error notice is role=alert; behind notices are hidden + inert + not tabbable
    const front = container.children[2];
    assert.equal(front.getAttribute('role'), 'alert');
    assert.equal(front.getAttribute('aria-hidden'), null);
    assert.equal(front.hasAttribute('inert'), false);
    for (const behind of [container.children[0], container.children[1]]) {
      assert.equal(behind.getAttribute('aria-hidden'), 'true');
      assert.equal(behind.hasAttribute('inert'), true);
      assert.equal(behind.getAttribute('role'), null);
      const closeBtn = findChild(behind, 'toast-close');
      assert.equal(closeBtn.getAttribute('tabindex'), '-1');
    }

    // Dismissing the front promotes the next notice
    findChild(front, 'toast-close').click();
    assert.equal(stack.size(), 2);
    const promoted = container.children[1];
    assert.equal(promoted.getAttribute('role'), 'status');
    assert.equal(promoted.getAttribute('aria-hidden'), null);
    assert.equal(promoted.hasAttribute('inert'), false);
    assert.equal(findChild(promoted, 'toast-close').getAttribute('tabindex'), null);

    // Unknown kind renders as info
    stack.push('bogus', 'five');
    assert.equal(container.children.at(-1).className, 'toast toast-info');

    // Undoable action: 9000ms lifetime, dismisses then calls onClick once
    let fired = 0;
    stack.push('warn', 'undo me', { label: '戻す', onClick: () => { fired += 1; } });
    assert.equal(stack.size(), 3);
    const undoToast = container.children.at(-1);
    assert.equal([...timers.values()].at(-1).ms, 9000);
    const actionBtn = findChild(undoToast, 'toast-action');
    assert.equal(actionBtn.textContent, '戻す');
    actionBtn.click();
    actionBtn.click();
    assert.equal(fired, 1);
    assert.equal(stack.size(), 2);
    assert.equal(container.children.includes(undoToast), false);

    // Hover/focus pauses the auto-dismiss timer and resume re-arms it
    stack.push('info', 'pause me');
    const pauseToast = container.children.at(-1);
    const pauseTimerId = [...timers.keys()].at(-1);
    assert.equal(timers.has(pauseTimerId), true);
    pauseToast.dispatch('pointerenter');
    assert.equal(timers.has(pauseTimerId), false);
    pauseToast.dispatch('pointerleave');
    assert.equal(timers.size, stack.size());
    const focusTimerId = [...timers.keys()].at(-1);
    pauseToast.dispatch('focusin');
    assert.equal(timers.has(focusTimerId), false);
    pauseToast.dispatch('focusout');
    assert.equal(timers.size, stack.size());

    // clear() cancels every timer and removes every node
    stack.clear();
    assert.equal(stack.size(), 0);
    assert.equal(container.children.length, 0);
    assert.equal(timers.size, 0);
  } finally {
    globalThis.document = prevDoc;
    globalThis.setTimeout = prevSetTimeout;
    globalThis.clearTimeout = prevClearTimeout;
  }
});

test('progress_steps: active/done/complete/unknown ids, progressbar attrs, and idempotent renders', async () => {
  const prevDoc = globalThis.document;
  globalThis.document = { createElement: (t) => createDomNode(t) };
  try {
    const { createProgressSteps } = await import('../webui/js/progress_steps.js');
    const rootEl = createDomNode('div');
    const listEl = createDomNode('ol');
    const countEl = createDomNode('span');
    const barEl = createDomNode('div');
    const fillEl = createDomNode('div');
    const steps = [
      { id: 'A', label: 'a' },
      { id: 'B', label: 'b' },
      { id: 'C', label: 'c' },
    ];
    const stepsUi = createProgressSteps({ rootEl, listEl, countEl, barEl, fillEl, steps });
    assert.equal(listEl.children.length, 3);
    assert.equal(listEl.children[1].getAttribute('data-step'), 'B');
    assert.equal(listEl.children[1].textContent, 'b');

    stepsUi.render({ activeId: 'B', doneIds: ['A', 'ZZZ'] });
    assert.equal(listEl.children[0].hasAttribute('data-done'), true);
    assert.equal(listEl.children[1].hasAttribute('data-active'), true);
    assert.equal(listEl.children[1].getAttribute('aria-current'), 'step');
    assert.equal(listEl.children[2].hasAttribute('data-active'), false);
    assert.equal(countEl.textContent, '1/3');
    assert.equal(barEl.getAttribute('aria-valuemin'), '0');
    assert.equal(barEl.getAttribute('aria-valuemax'), '3');
    assert.equal(barEl.getAttribute('aria-valuenow'), '1');
    assert.equal(barEl.getAttribute('aria-valuetext'), '1 / 3 工程完了');
    assert.equal(fillEl.style.transform, `scaleX(${1 / 3})`);
    assert.equal(rootEl.hasAttribute('data-complete'), false);

    // Active id already done is ignored
    stepsUi.render({ activeId: 'A', doneIds: ['A'] });
    assert.equal(listEl.children[0].hasAttribute('data-done'), true);
    assert.equal(listEl.children[0].hasAttribute('data-active'), false);
    assert.equal(countEl.textContent, '1/3');

    // Unknown active id ignored
    stepsUi.render({ activeId: 'NOPE', doneIds: [] });
    assert.equal(listEl.children[0].hasAttribute('data-active'), false);
    assert.equal(countEl.textContent, '0/3');
    assert.equal(fillEl.style.transform, 'scaleX(0)');

    // complete marks every step done, ignores activeId
    stepsUi.render({ activeId: 'B', complete: true });
    for (const row of listEl.children) assert.equal(row.hasAttribute('data-done'), true);
    assert.equal(rootEl.hasAttribute('data-complete'), true);
    assert.equal(countEl.textContent, '3/3');
    assert.equal(barEl.getAttribute('aria-valuenow'), '3');
    assert.equal(barEl.getAttribute('aria-valuetext'), '3 / 3 工程完了');
    assert.equal(fillEl.style.transform, 'scaleX(1)');

    // Repeated identical render is idempotent
    stepsUi.render({ activeId: 'B', complete: true });
    assert.equal(countEl.textContent, '3/3');
    assert.equal(rootEl.hasAttribute('data-complete'), true);
    assert.equal(barEl.getAttribute('aria-valuenow'), '3');

    // Total 0 → progress 0, no data-complete
    const zeroRoot = createDomNode('div');
    const zeroList = createDomNode('ol');
    const zeroCount = createDomNode('span');
    const zeroBar = createDomNode('div');
    const zeroFill = createDomNode('div');
    const zero = createProgressSteps({
      rootEl: zeroRoot, listEl: zeroList, countEl: zeroCount, barEl: zeroBar, fillEl: zeroFill, steps: [],
    });
    zero.render({ complete: true });
    assert.equal(zeroRoot.hasAttribute('data-complete'), false);
    assert.equal(zeroBar.getAttribute('aria-valuenow'), '0');
    assert.equal(zeroBar.getAttribute('aria-valuetext'), '0 / 0 工程完了');
    assert.equal(zeroFill.style.transform, 'scaleX(0)');
    assert.equal(zeroCount.textContent, '0/0');
  } finally {
    globalThis.document = prevDoc;
  }
});

test('working_pill: start/setPhase/finish/reset, elapsed time, and duration formatting', async () => {
  const { createWorkingPill, formatElapsed } = await import('../webui/js/working_pill.js');
  assert.equal(formatElapsed(5), '5s');
  assert.equal(formatElapsed(59), '59s');
  assert.equal(formatElapsed(60), '1m 00s');
  assert.equal(formatElapsed(125), '2m 05s');
  assert.equal(formatElapsed(3600), '1h 00m');
  assert.equal(formatElapsed(3725), '1h 02m');

  let clock = 1000;
  const rootEl = createDomNode('div');
  const labelEl = createDomNode('span');
  const pill = createWorkingPill({ rootEl, labelEl, now: () => clock });
  assert.equal(rootEl.getAttribute('role'), 'status');
  assert.equal(rootEl.getAttribute('aria-live'), 'polite');
  assert.equal(rootEl.hidden, true);
  assert.equal(rootEl.dataset.state, 'idle');
  assert.equal(pill.isActive(), false);
  assert.equal(pill.elapsedMs(), 0);

  // finish / setPhase while idle are no-ops
  pill.finish('完了');
  pill.setPhase('x');
  assert.equal(rootEl.hidden, true);
  assert.equal(rootEl.dataset.state, 'idle');
  assert.equal(labelEl.textContent, '');

  pill.start('実行中');
  assert.equal(pill.isActive(), true);
  assert.equal(rootEl.hidden, false);
  assert.equal(rootEl.dataset.state, 'active');
  assert.equal(labelEl.textContent, '実行中');

  clock = 4200;
  assert.equal(pill.elapsedMs(), 3200);
  pill.setPhase('ステップ2 [2/3]');
  assert.equal(labelEl.textContent, 'ステップ2 [2/3]');

  // start while active behaves as setPhase and never restarts the timer
  clock = 9000;
  pill.start('ステップ3 [3/3]');
  assert.equal(labelEl.textContent, 'ステップ3 [3/3]');
  assert.equal(pill.elapsedMs(), 8000);

  pill.finish('完了');
  assert.equal(pill.isActive(), false);
  assert.equal(rootEl.dataset.state, 'done');
  assert.equal(rootEl.hidden, false);
  assert.equal(labelEl.textContent, '完了 (8s)');

  // finish again is a no-op (does not restart)
  clock = 60000;
  pill.finish('失敗');
  assert.equal(labelEl.textContent, '完了 (8s)');

  // Minimum 1s
  clock = 100000;
  pill.start('A');
  pill.finish('失敗');
  assert.equal(labelEl.textContent, '失敗 (1s)');

  pill.reset();
  assert.equal(rootEl.dataset.state, 'idle');
  assert.equal(rootEl.hidden, true);
  assert.equal(labelEl.textContent, '');
  assert.equal(pill.isActive(), false);
});

test('decision_inbox: choices fire once, confirm then remove, superseded timers ignored', async () => {
  const prevDoc = globalThis.document;
  globalThis.document = { createElement: (t) => createDomNode(t) };
  try {
    const { createDecisionInbox } = await import('../webui/js/decision_inbox.js');
    const containerEl = createDomNode('div');
    const calls = [];
    const timers = new Map();
    let nextTimer = 1;
    const inbox = createDecisionInbox({
      containerEl,
      onDecide: (decision, choice) => calls.push([decision.id, choice]),
      confirmMs: 1100,
      scheduler: (fn) => { const id = nextTimer++; timers.set(id, fn); return id; },
      cancelScheduler: (id) => { timers.delete(id); },
    });
    assert.equal(containerEl.hidden, true);

    inbox.show([]);
    assert.equal(containerEl.hidden, true);
    assert.equal(inbox.openCount(), 0);
    const header = containerEl.children[0];
    assert.equal(header.getAttribute('aria-live'), 'polite');
    assert.equal(header.textContent, '確認待ちはありません');

    inbox.show([
      { id: 'cand-0', title: '前進', detail: '「まえ」→ 前に進む', primary: '実行', secondary: '実行しない' },
      { id: 'cand-1', title: '旋回', primary: '実行', secondary: '実行しない' },
    ]);
    assert.equal(containerEl.hidden, false);
    assert.equal(inbox.openCount(), 2);
    assert.equal(header.textContent, '2 件の確認待ち');
    const list = containerEl.children[1];
    assert.equal(list.children.length, 2);

    const row = list.children[0];
    assert.equal(row.children[0].textContent, '前進');
    assert.equal(row.children[1].textContent, '「まえ」→ 前に進む');
    const actions = row.children[2];
    const primaryBtn = actions.children[0];
    const secondaryBtn = actions.children[1];
    assert.equal(primaryBtn.tagName, 'BUTTON');
    assert.equal(primaryBtn.type, 'button');
    assert.equal(primaryBtn.textContent, '実行');
    assert.equal(secondaryBtn.tagName, 'BUTTON');
    assert.equal(secondaryBtn.textContent, '実行しない');

    primaryBtn.click();
    assert.deepEqual(calls, [['cand-0', 'primary']]);
    // Later clicks on the same decision are ignored
    primaryBtn.click();
    secondaryBtn.click();
    assert.deepEqual(calls, [['cand-0', 'primary']]);

    const confirm = actions.children[0];
    assert.equal(confirm.getAttribute('role'), 'status');
    assert.ok(confirm.textContent.includes('実行'));
    assert.equal(timers.size, 1);

    // Confirm timer removes the row and decrements the header count
    const [[tid, fn]] = [...timers.entries()];
    timers.delete(tid);
    fn();
    assert.equal(inbox.openCount(), 1);
    assert.equal(header.textContent, '1 件の確認待ち');
    assert.equal(list.children.length, 1);

    // Secondary choice fires once (row without detail has title + actions)
    const row2 = list.children[0];
    const actions2 = findChild(row2, 'decision-actions');
    actions2.children[1].click();
    assert.deepEqual(calls.at(-1), ['cand-1', 'secondary']);

    // A superseded show() cancels stale timers and stale callbacks cannot mutate new DOM
    const staleTimers = [...timers.values()];
    inbox.show([{ id: 'cand-9', title: '待機', primary: '実行', secondary: '実行しない' }]);
    assert.equal(timers.size, 0);
    for (const stale of staleTimers) stale();
    assert.equal(inbox.openCount(), 1);
    assert.equal(containerEl.children[1].children.length, 1);
    assert.equal(header.textContent, '1 件の確認待ち');

    inbox.clear();
    assert.equal(inbox.openCount(), 0);
    assert.equal(containerEl.hidden, true);
    assert.equal(containerEl.children[1].children.length, 0);
  } finally {
    globalThis.document = prevDoc;
  }
});

test('command_card: expand/collapse, retry only for failed parsed entries, copy feedback never throws', async () => {
  const prevDoc = globalThis.document;
  const prevSetTimeout = globalThis.setTimeout;
  const prevClearTimeout = globalThis.clearTimeout;
  const timers = new Map();
  let nextTimer = 1;
  globalThis.setTimeout = (fn) => { const id = nextTimer++; timers.set(id, fn); return id; };
  globalThis.clearTimeout = (id) => { timers.delete(id); };
  globalThis.document = { createElement: (t) => createDomNode(t) };
  try {
    const { createCommandCard } = await import('../webui/js/command_card.js');
    const item = {
      time: '12:00:00',
      text: '前に1m',
      summary: '前進 1m',
      tier: 'Rule',
      statusText: '送信',
      tone: 'ok',
      parsed: { intent: 'move', command: { action: 'move', linear_x_m: 1 } },
    };
    const card = createCommandCard({ item, idPrefix: 'cmd-hist-0' });
    assert.equal(card.tagName, 'LI');
    const head = card.children[0];
    const detail = card.children[1];
    assert.equal(head.tagName, 'BUTTON');
    assert.equal(head.type, 'button');
    assert.equal(head.getAttribute('aria-expanded'), 'false');
    assert.equal(head.getAttribute('aria-controls'), detail.id);
    assert.equal(detail.id, 'cmd-hist-0-detail');
    assert.equal(detail.hidden, true);
    const pre = detail.children[0];
    assert.equal(pre.tagName, 'PRE');
    assert.equal(pre.textContent, JSON.stringify(item.parsed, null, 2));
    // Successful entry: no retry; no clipboard + no onCopy → no copy button, no actions row
    assert.equal(detail.children.length, 1);

    head.click();
    assert.equal(head.getAttribute('aria-expanded'), 'true');
    assert.equal(detail.hidden, false);
    head.click();
    assert.equal(head.getAttribute('aria-expanded'), 'false');
    assert.equal(detail.hidden, true);

    // Failed entry with parsed payload exposes retry + copy
    const retried = [];
    const copied = [];
    const bad = { ...item, tone: 'bad', statusText: 'エラー' };
    const badCard = createCommandCard({
      item: bad,
      idPrefix: 'cmd-hist-1',
      onRetry: (entry) => retried.push(entry),
      onCopy: (json) => copied.push(json),
    });
    const actions = badCard.children[1].children[1];
    const retryBtn = findChild(actions, 'cmd-card-retry');
    const copyBtn = findChild(actions, 'cmd-card-copy');
    assert.ok(retryBtn);
    assert.ok(copyBtn);
    retryBtn.click();
    retryBtn.click();
    assert.equal(retried.length, 1);
    assert.equal(retried[0], bad);
    copyBtn.click();
    assert.equal(copied.length, 1);
    assert.equal(copied[0], JSON.stringify(bad.parsed, null, 2));
    assert.equal(copyBtn.textContent, 'コピー済');
    // Feedback resets after the timer
    for (const fn of timers.values()) fn();
    assert.equal(copyBtn.textContent, 'JSON コピー');

    // Failed entry without parsed payload never exposes retry
    const noParsed = createCommandCard({
      item: { ...bad, parsed: null },
      onRetry: () => { throw new Error('should not retry'); },
    });
    assert.equal(noParsed.children[1].children.length, 1);

    // Copy callback that throws must not throw uncaught
    const throwing = createCommandCard({
      item: bad,
      onCopy: () => { throw new Error('denied'); },
    });
    const throwingActions = throwing.children[1].children[1];
    const copyThrowing = findChild(throwingActions, 'cmd-card-copy');
    assert.doesNotThrow(() => copyThrowing.click());
    assert.equal(copyThrowing.textContent, 'コピー失敗');
  } finally {
    globalThis.document = prevDoc;
    globalThis.setTimeout = prevSetTimeout;
    globalThis.clearTimeout = prevClearTimeout;
  }
});

test('empty_state: attributes, icon tile, optional text/action, bare/tall flags', async () => {
  const prevDoc = globalThis.document;
  globalThis.document = {
    createElement: (t) => createDomNode(t),
    createElementNS: (_ns, t) => createDomNode(t),
  };
  try {
    const { createEmptyState } = await import('../webui/js/empty_state.js');
    const action = createDomNode('button');
    const state = createEmptyState({ title: '空です', text: '説明', icon: 'log', action, bare: true, tall: true });
    assert.equal(state.className, 'empty-state');
    assert.equal(state.hasAttribute('data-bare'), true);
    assert.equal(state.hasAttribute('data-tall'), true);
    const [tile, title, text, actionWrap] = state.children;
    assert.equal(tile.className, 'empty-state-icon');
    assert.equal(tile.getAttribute('aria-hidden'), 'true');
    assert.equal(title.textContent, '空です');
    assert.equal(text.textContent, '説明');
    assert.equal(actionWrap.children[0], action);

    const minimal = createEmptyState({ title: 'only title', icon: null });
    assert.equal(minimal.hasAttribute('data-bare'), false);
    assert.equal(minimal.hasAttribute('data-tall'), false);
    assert.equal(minimal.children.length, 1);
    assert.equal(minimal.children[0].className, 'empty-state-title');
    assert.equal(minimal.children[0].textContent, 'only title');
  } finally {
    globalThis.document = prevDoc;
  }
});

test('events: event log renders shared empty state and toasts delegate to the notification stack', async () => {
  const prevDoc = globalThis.document;
  const prevSetTimeout = globalThis.setTimeout;
  const prevClearTimeout = globalThis.clearTimeout;
  let nextId = 1;
  const timers = new Map();
  globalThis.setTimeout = (fn, ms) => { const id = nextId++; timers.set(id, { fn, ms }); return id; };
  globalThis.clearTimeout = (id) => { timers.delete(id); };
  globalThis.document = { createElement: (t) => createDomNode(t) };
  try {
    const { createEventLog } = await import('../webui/js/events.js');
    const listEl = createDomNode('ol');
    const toastsEl = createDomNode('div');
    const clearButton = createDomNode('button');
    const filterAllButton = createDomNode('button');
    const filterWarnButton = createDomNode('button');
    const log = createEventLog({ listEl, toastsEl, clearButton, filterAllButton, filterWarnButton });

    log.info('hello');
    assert.equal(listEl.children.length, 1);
    assert.equal(listEl.children[0].className, 'event event-info');

    clearButton.click();
    assert.equal(listEl.children.length, 1);
    const emptyLi = listEl.children[0];
    assert.equal(emptyLi.className, 'event-empty');
    assert.equal(emptyLi.children[0].className, 'empty-state');
    assert.equal(emptyLi.children[0].children[1].textContent, 'イベントはまだありません');
    // Clearing entries offers an undo toast that restores the snapshot.
    assert.equal(toastsEl.children.length, 1);
    const clearUndoBtn = findChild(toastsEl.children[0], 'toast-action');
    assert.equal(clearUndoBtn.textContent, '元に戻す');
    clearUndoBtn.click();
    assert.equal(listEl.children.length, 1);
    assert.equal(listEl.children[0].className, 'event event-info');
    clearButton.click();
    const dismissClearBtn = findChild(toastsEl.children[0], 'toast-close');
    dismissClearBtn?.click();

    filterWarnButton.click();
    assert.equal(listEl.children[0].children[0].children[1].textContent, '警告・エラーはありません');
    filterAllButton.click();
    assert.equal(listEl.children[0].children[0].children[1].textContent, 'イベントはまだありません');

    // report() routes toasts through the stack: max 3, error uses role=alert
    log.error('boom');
    assert.equal(toastsEl.children.length, 1);
    assert.equal(toastsEl.children[0].getAttribute('role'), 'alert');
    log.warn('careful');
    assert.equal(toastsEl.children.length, 2);
    assert.equal(toastsEl.children[0].getAttribute('aria-hidden'), 'true');
    assert.equal(toastsEl.children[1].getAttribute('role'), 'status');
    log.warn('third');
    assert.equal(toastsEl.children.length, 3);
    assert.equal(timers.size, 3);

    // undoable keeps its action button and 9000ms lifetime, capped at 3 visible
    let undone = 0;
    log.undoable('undo me', '戻す', () => { undone += 1; }, 'warn');
    assert.equal(toastsEl.children.length, 3);
    assert.equal(timers.size, 3);
    const undoToast = toastsEl.children[2];
    const actionBtn = findChild(undoToast, 'toast-action');
    assert.equal(actionBtn.textContent, '戻す');
    assert.equal([...timers.values()].at(-1).ms, 9000);
    actionBtn.click();
    assert.equal(undone, 1);
    assert.equal(toastsEl.children.length, 2);
    // info() adds only to the log, never toasts
    log.info('quiet');
    assert.equal(toastsEl.children.length, 2);
  } finally {
    globalThis.document = prevDoc;
    globalThis.setTimeout = prevSetTimeout;
    globalThis.clearTimeout = prevClearTimeout;
  }
});

test('arm_panel: pipeline progress mapping from /api/arm/status', async () => {
  const prevDoc = globalThis.document;
  const prevFetch = globalThis.fetch;
  const prevWin = globalThis.window;
  globalThis.document = { createElement: (t) => createDomNode(t), addEventListener() {} };
  globalThis.window = { addEventListener() {} };
  let status = { available: true, base_state: 'VISUAL_ALIGN', state: 'VISUAL_ALIGN', telemetry: {} };
  globalThis.fetch = async () => ({ ok: true, status: 200, json: async () => status });
  try {
    const { createArmPanel } = await import('../webui/js/arm_panel.js');
    const rootEl = createDomNode('div');
    const pipelineEl = createDomNode('ol');
    const countEl = createDomNode('span');
    const barEl = createDomNode('div');
    const fillEl = createDomNode('div');
    const panel = createArmPanel({
      badgeEl: createDomNode('span'),
      stateEl: createDomNode('span'),
      targetEl: createDomNode('span'),
      collectedEl: createDomNode('span'),
      accuracyEl: createDomNode('span'),
      pipelineEl,
      progressEl: rootEl,
      progressCountEl: countEl,
      progressBarEl: barEl,
      progressFillEl: fillEl,
      triggerEl: createDomNode('button'),
      resetEl: createDomNode('button'),
      stopToggleEl: createDomNode('button'),
      onState() {},
      onNotice() {},
    });
    const steps = ['SEARCHING', 'PRE_GRASP', 'VISUAL_ALIGN', 'GRASPING', 'LIFTING', 'DROPPING', 'RETURN_SCAN'];

    await panel.poll();
    assert.equal(pipelineEl.children.length, 7);
    const activeIdx = steps.indexOf('VISUAL_ALIGN');
    pipelineEl.children.forEach((row, idx) => {
      assert.equal(row.getAttribute('data-step'), steps[idx]);
      assert.equal(row.hasAttribute('data-active'), idx === activeIdx);
      assert.equal(row.hasAttribute('data-done'), idx < activeIdx);
      assert.equal(row.getAttribute('aria-current'), idx === activeIdx ? 'step' : null);
    });
    assert.equal(countEl.textContent, '2/7');
    assert.equal(barEl.getAttribute('aria-valuemin'), '0');
    assert.equal(barEl.getAttribute('aria-valuemax'), '7');
    assert.equal(barEl.getAttribute('aria-valuenow'), '2');
    assert.equal(barEl.getAttribute('aria-valuetext'), '2 / 7 工程完了');
    assert.equal(fillEl.style.transform, `scaleX(${2 / 7})`);
    assert.equal(rootEl.hasAttribute('data-complete'), false);

    // MISSION_COMPLETE → all seven done + complete state
    status = { available: true, base_state: 'MISSION_COMPLETE', state: 'MISSION_COMPLETE', telemetry: {} };
    await panel.poll();
    for (const row of pipelineEl.children) {
      assert.equal(row.hasAttribute('data-done'), true);
      assert.equal(row.hasAttribute('data-active'), false);
      assert.equal(row.getAttribute('aria-current'), null);
    }
    assert.equal(rootEl.hasAttribute('data-complete'), true);
    assert.equal(countEl.textContent, '7/7');
    assert.equal(barEl.getAttribute('aria-valuenow'), '7');
    assert.equal(barEl.getAttribute('aria-valuetext'), '7 / 7 工程完了');
    assert.equal(fillEl.style.transform, 'scaleX(1)');

    // GRASP_MISSED / RECOVERY never leak an active step
    for (const st of ['GRASP_MISSED', 'RECOVERY']) {
      status = { available: true, base_state: st, state: st, telemetry: {} };
      await panel.poll();
      for (const row of pipelineEl.children) {
        assert.equal(row.hasAttribute('data-active'), false);
        assert.equal(row.hasAttribute('data-done'), false);
      }
      assert.equal(rootEl.hasAttribute('data-complete'), false);
      assert.equal(countEl.textContent, '0/7');
      assert.equal(barEl.getAttribute('aria-valuenow'), '0');
    }

    // unavailable → reset active/done
    status = { available: false };
    await panel.poll();
    assert.equal(countEl.textContent, '0/7');
    assert.equal(barEl.getAttribute('aria-valuenow'), '0');
    assert.equal(rootEl.hasAttribute('data-complete'), false);
  } finally {
    globalThis.document = prevDoc;
    globalThis.fetch = prevFetch;
    globalThis.window = prevWin;
  }
});

test('command_panel: working pill follows /api/command/status and history renders expandable cards', async () => {
  const prevDoc = globalThis.document;
  const prevWin = globalThis.window;
  const prevFetch = globalThis.fetch;
  const prevDateNow = Date.now;
  let now = 1000000;
  Date.now = () => now;
  globalThis.document = {
    createElement: (t) => createDomNode(t),
    addEventListener() {},
    hidden: false,
  };
  globalThis.window = {};
  const responses = [];
  globalThis.fetch = async () => ({
    ok: true,
    status: 200,
    json: async () => responses.shift() ?? {},
  });
  try {
    const { createCommandPanel } = await import('../webui/js/command_panel.js');
    const historyEl = createDomNode('ol');
    const candidatesEl = createDomNode('div');
    const workingPillEl = createDomNode('div');
    const workingPillLabelEl = createDomNode('span');
    const inputEl = createDomNode('input');
    const formEl = createDomNode('form');
    const panel = createCommandPanel({
      badgeEl: createDomNode('span'),
      voiceBtn: createDomNode('button'),
      voiceStatusEl: createDomNode('span'),
      autoExecEl: createDomNode('input'),
      formEl,
      inputEl,
      cancelEl: createDomNode('button'),
      presetsEl: createDomNode('div'),
      previewIntentEl: createDomNode('span'),
      previewTierEl: createDomNode('span'),
      previewSummaryEl: createDomNode('p'),
      candidatesEl,
      previewJsonEl: createDomNode('pre'),
      getWaypoints: () => [],
      statusMsgEl: createDomNode('p'),
      progressBarEl: createDomNode('div'),
      workingPillEl,
      workingPillLabelEl,
      historyEl,
      onNotice() {},
      onState() {},
    });

    // Empty history renders the shared empty state inside a valid <li>
    assert.equal(historyEl.children.length, 1);
    const emptyLi = historyEl.children[0];
    assert.equal(emptyLi.tagName, 'LI');
    assert.equal(emptyLi.children[0].className, 'empty-state');
    assert.equal(emptyLi.children[0].children[1].textContent, '実行履歴はありません');

    // Decision inbox mounted into #cmd-candidates and hidden while there is no ambiguity
    assert.equal(candidatesEl.hidden, true);
    assert.equal(candidatesEl.children[0].getAttribute('aria-live'), 'polite');
    assert.equal(candidatesEl.children[0].textContent, '確認待ちはありません');

    // Idle pill hidden
    assert.equal(workingPillEl.hidden, true);
    assert.equal(workingPillEl.dataset.state, 'idle');

    // Running poll starts the pill with the step suffix
    responses.push({ state: 'running', message: '前進中', progress: 0.2, step_index: 0, step_count: 3 });
    await panel.poll();
    assert.equal(workingPillEl.hidden, false);
    assert.equal(workingPillEl.dataset.state, 'active');
    assert.equal(workingPillLabelEl.textContent, '前進中 [1/3]');
    assert.equal(panel.isRunning(), true);

    // Repeated running poll updates the phase label without restarting elapsed time
    now += 2000;
    responses.push({ state: 'running', message: '旋回中', progress: 0.6, step_index: 1, step_count: 3 });
    await panel.poll();
    assert.equal(workingPillEl.dataset.state, 'active');
    assert.equal(workingPillLabelEl.textContent, '旋回中 [2/3]');

    // Succeeded → done with elapsed computed from the run start
    now += 2000;
    responses.push({ state: 'succeeded', message: '完了', raw_text: '前に1m' });
    await panel.poll();
    assert.equal(workingPillEl.dataset.state, 'done');
    assert.equal(workingPillEl.hidden, false);
    assert.equal(workingPillLabelEl.textContent, '完了 (4s)');
    assert.equal(panel.isRunning(), false);

    // Later succeeded polls do not restart or recompute
    now += 5000;
    responses.push({ state: 'succeeded', message: '完了', raw_text: '前に1m' });
    await panel.poll();
    assert.equal(workingPillLabelEl.textContent, '完了 (4s)');

    // Failed → terminal label with minimum 1s
    responses.push({ state: 'running', message: '実行中', step_index: 0, step_count: 1 });
    await panel.poll();
    assert.equal(workingPillEl.dataset.state, 'active');
    now += 1000;
    responses.push({ state: 'failed', message: 'エラー' });
    await panel.poll();
    assert.equal(workingPillEl.dataset.state, 'done');
    assert.equal(workingPillLabelEl.textContent, '失敗 (1s)');

    // Idle hides the pill
    responses.push({ state: 'idle', message: '待機中' });
    await panel.poll();
    assert.equal(workingPillEl.hidden, true);
    assert.equal(workingPillEl.dataset.state, 'idle');

    // Executing a command adds an expandable card carrying parsed JSON
    inputEl.value = '前に1m進んで';
    inputEl.dispatch('input');
    responses.push({});
    formEl.dispatch('submit');
    await new Promise((resolve) => setTimeout(resolve, 0));
    assert.equal(historyEl.children.length, 1);
    const card = historyEl.children[0];
    assert.equal(String(card.className).split(/\s+/).includes('cmd-card'), true);
    const head = card.children[0];
    assert.equal(head.getAttribute('aria-expanded'), 'false');
    head.click();
    assert.equal(head.getAttribute('aria-expanded'), 'true');
    const pre = card.children[1].children[0];
    assert.equal(JSON.parse(pre.textContent).intent, 'move');
  } finally {
    Date.now = prevDateNow;
    globalThis.document = prevDoc;
    globalThis.window = prevWin;
    globalThis.fetch = prevFetch;
  }
});

test('map_view: explicit data-theme drives the map LUT and re-themes on meister:themechange', async () => {
  const prevWin = globalThis.window;
  const prevDoc = globalThis.document;
  const prevRaf = globalThis.requestAnimationFrame;
  const prevStyle = globalThis.getComputedStyle;
  const prevRO = globalThis.ResizeObserver;

  let captured = null;
  const makeCtx = () => ({
    setTransform() {}, clearRect() {}, save() {}, restore() {}, beginPath() {},
    moveTo() {}, lineTo() {}, arc() {}, rect() {}, closePath() {}, stroke() {}, fill() {},
    drawImage() {}, translate() {}, rotate() {}, setLineDash() {},
    strokeText() {}, fillText() {}, fillRect() {},
    getImageData: (_x, _y, w, h) => ({ data: new Uint8ClampedArray(w * h * 4) }),
    createImageData: (w, h) => ({ data: new Uint8ClampedArray(w * h * 4) }),
    putImageData(imgData) { captured = Array.from(imgData.data.slice(0, 4)); },
  });
  const ctx = makeCtx();
  const canvas = Object.assign(createFakeElement('canvas'), {
    width: 400,
    height: 300,
    getContext: () => ctx,
    getBoundingClientRect: () => ({ width: 400, height: 300, left: 0, top: 0 }),
    setPointerCapture() { throw new Error('synthetic pointer'); },
  });
  canvas.parentElement = { getBoundingClientRect: () => ({ width: 400, height: 300 }) };

  const winListeners = new Map();
  const rafQueue = [];
  globalThis.window = {
    devicePixelRatio: 1,
    addEventListener(type, fn) {
      if (!winListeners.has(type)) winListeners.set(type, new Set());
      winListeners.get(type).add(fn);
    },
    // OS reports dark, but the explicit preference below is light.
    matchMedia: () => ({ matches: true, addEventListener() {} }),
  };
  globalThis.document = {
    documentElement: { dataset: { theme: 'light' } },
    createElement: (tag) => {
      if (tag === 'canvas') {
        return { width: 0, height: 0, getContext: () => makeCtx() };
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
      onPlace() {}, onPose() {}, onSelectWaypoint() {}, onNotice() {},
      onCursor() {}, onZoom() {}, onFollowChange() {}, onDisplayPose() {},
    });
    assert.equal(winListeners.has('meister:themechange'), true);

    view.setMapMeta({ width: 100, height: 100, resolution: 0.05, origin: { x: 0, y: 0 } });
    view.setImage({ width: 1, height: 1 });
    // Explicit light under OS dark → industrial light wall tone (#141413 → rgb 20,20,19)
    assert.deepEqual(captured, [20, 20, 19, 255]);

    // Flipping the explicit theme re-themes the stored grayscale map via onAppearanceChange
    globalThis.document.documentElement.dataset.theme = 'dark';
    for (const fn of winListeners.get('meister:themechange')) fn({ detail: { pref: 'dark', resolved: 'dark' } });
    assert.deepEqual(captured, [240, 240, 238, 255]);
  } finally {
    globalThis.window = prevWin;
    globalThis.document = prevDoc;
    globalThis.requestAnimationFrame = prevRaf;
    globalThis.getComputedStyle = prevStyle;
    globalThis.ResizeObserver = prevRO;
  }
});

test('map_view: velocity feedforward advances display pose smoothly between sparse pose polls', async () => {
  const prevWin = globalThis.window;
  const prevDoc = globalThis.document;
  const prevPerf = globalThis.performance;
  const prevRaf = globalThis.requestAnimationFrame;
  const prevCancelRaf = globalThis.cancelAnimationFrame;
  const prevGcs = globalThis.getComputedStyle;
  const prevRo = globalThis.ResizeObserver;

  let nowMs = 1000;
  let rafCb = null;
  globalThis.performance = { now: () => nowMs };
  globalThis.requestAnimationFrame = (cb) => { rafCb = cb; return 1; };
  globalThis.cancelAnimationFrame = () => { rafCb = null; };
  globalThis.getComputedStyle = () => ({ getPropertyValue: () => '' });
  globalThis.ResizeObserver = class { observe() {} disconnect() {} };
  globalThis.window = {
    devicePixelRatio: 1,
    addEventListener() {},
    removeEventListener() {},
    matchMedia: () => ({ matches: false, addEventListener() {} }),
  };
  globalThis.document = {
    documentElement: { getAttribute: () => 'dark' },
    addEventListener() {},
    removeEventListener() {},
  };

  try {
    const { createMapView } = await import('../webui/js/map_view.js');
    const canvas = createFakeElement('canvas');
    canvas.getContext = () => ({
      setTransform() {}, clearRect() {}, save() {}, restore() {},
      beginPath() {}, moveTo() {}, lineTo() {}, stroke() {}, fill() {},
      rect() {}, fillRect() {}, translate() {}, rotate() {}, closePath() {},
      arc() {}, strokeText() {}, fillText() {}, drawImage() {},
    });
    canvas.getBoundingClientRect = () => ({ width: 400, height: 300, left: 0, top: 0 });
    const stage = createFakeElement('div');
    stage.getBoundingClientRect = () => ({ width: 400, height: 300, left: 0, top: 0 });

    const displayed = [];
    const view = createMapView({
      canvas,
      stage,
      onDisplayPose: (pose) => displayed.push({ ...pose }),
    });
    view.setRobot({ x: 0, y: 0, yaw: 0, vx: 0.5, vy: 0, wz: 0 });
    assert.equal(displayed.length, 1);

    // Advance 100 ms without a new pose poll -> display pose should glide forward smoothly.
    nowMs = 1100;
    if (rafCb) rafCb(nowMs);
    assert.ok(displayed.length >= 2);
    const last = displayed[displayed.length - 1];
    assert.ok(last.x > 0.01 && last.x <= 0.055, );
    assert.equal(last.y, 0);
  } finally {
    globalThis.window = prevWin;
    globalThis.document = prevDoc;
    globalThis.performance = prevPerf;
    globalThis.requestAnimationFrame = prevRaf;
    globalThis.cancelAnimationFrame = prevCancelRaf;
    globalThis.getComputedStyle = prevGcs;
    globalThis.ResizeObserver = prevRo;
  }
});

test('affectui: command_card openOnError, durationMs, and --aui-* token bridge', async () => {
  const prevDoc = globalThis.document;
  globalThis.document = { createElement: (t) => createDomNode(t) };
  try {
    const { createCommandCard } = await import('../webui/js/command_card.js');
    const bad = {
      time: '12:01:00',
      text: '右に回って',
      summary: '失敗',
      tier: 'Rule',
      statusText: 'エラー',
      tone: 'bad',
      durationMs: 1450,
      parsed: { intent: 'rotate', error: 'timeout' },
    };
    const card = createCommandCard({ item: bad, idPrefix: 'cmd-err-0', openOnError: true });
    const head = card.children[0];
    const detail = card.children[1];
    assert.equal(card.dataset.open, 'true');
    assert.equal(head.getAttribute('aria-expanded'), 'true');
    assert.equal(detail.hidden, false);
    const meta = head.children[0];
    assert.equal(findChild(meta, 'cmd-card-duration')?.textContent, '1.5s');
    assert.ok(findChild(meta, 'cmd-card-chevron'));

    head.click();
    assert.equal(card.dataset.open, 'false');
    assert.equal(detail.hidden, true);
  } finally {
    globalThis.document = prevDoc;
  }

  const fs = await import('node:fs');
  const css = fs.readFileSync(new URL('../webui/style.css', import.meta.url), 'utf8');
  for (const token of ['--aui-font:', '--aui-ink:', '--aui-surface:', '--aui-border:', '--aui-primary:', '--aui-focus:', '--aui-danger:', '--aui-success:', '--aui-ease:']) {
    assert.ok(css.includes(token), `style.css missing affectUI token ${token}`);
  }
  const html = fs.readFileSync(new URL('../webui/index.html', import.meta.url), 'utf8');
  const rayMatches = html.match(/class="working-ray"/g) || [];
  assert.equal(rayMatches.length, 8);
});
