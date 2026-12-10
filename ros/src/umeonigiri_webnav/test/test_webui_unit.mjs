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
