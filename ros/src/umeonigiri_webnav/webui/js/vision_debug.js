// SPDX-License-Identifier: MIT
'use strict';

// Vision Debug panel: large aspect-preserved camera image with detection boxes
// and a center-point marker per detection, scaled to the live stage rectangle.

import { getJson } from './api.js';
import { age, percent } from './format.js';

export const STALE_AFTER_MS = 2500;
const POLL_MS = 300;
const STREAM_RETRY_MS = 1500;

function toFinite(value) {
  if (typeof value === 'number') return Number.isFinite(value) ? value : null;
  if (typeof value === 'string' && value.trim() !== '') {
    const parsed = Number(value);
    return Number.isFinite(parsed) ? parsed : null;
  }
  return null;
}

function firstFinite(...values) {
  for (const value of values) {
    const parsed = toFinite(value);
    if (parsed !== null) return parsed;
  }
  return null;
}

// Accepts the legacy /api/vision detection shape ({x, y, width, height} where x/y is
// the ROS Detection2D bbox center) and the debug shape ({x, y, w, h, cx, cy} where
// x/y is the top-left corner). Always returns a top-left-origin bbox whose cx/cy is
// recomputed as the geometric box center so the marker always sits at the box center.
export function normalizeDetection(detection) {
  const det = detection && typeof detection === 'object' ? detection : {};
  const label =
    det.label !== undefined && det.label !== null && String(det.label) !== ''
      ? String(det.label)
      : 'unknown';
  const score = firstFinite(det.score, det.confidence, det.conf) ?? 0;
  const rawWidth = firstFinite(det.width, det.w) ?? 0;
  const rawHeight = firstFinite(det.height, det.h) ?? 0;
  const width = Math.max(0, rawWidth);
  const height = Math.max(0, rawHeight);

  const x = firstFinite(det.x);
  const y = firstFinite(det.y);
  const leftInput = firstFinite(det.left);
  const topInput = firstFinite(det.top);
  const cxInput = firstFinite(det.cx);
  const cyInput = firstFinite(det.cy);
  const hasExplicitCenter = cxInput !== null && cyInput !== null;
  const hasShortSize = toFinite(det.w) !== null || toFinite(det.h) !== null;

  let left = 0;
  let top = 0;
  if (leftInput !== null && topInput !== null) {
    left = leftInput;
    top = topInput;
  } else if (x !== null && y !== null) {
    let topLeftOrigin = hasShortSize && !hasExplicitCenter;
    if (hasExplicitCenter) {
      // Infer whether x/y is top-left or center by checking which matches the reported center.
      const centerErr = Math.abs(x - cxInput) + Math.abs(y - cyInput);
      const topLeftErr =
        Math.abs(x + width / 2 - cxInput) + Math.abs(y + height / 2 - cyInput);
      topLeftOrigin = topLeftErr <= centerErr;
    }
    if (topLeftOrigin) {
      left = x;
      top = y;
    } else {
      left = x - width / 2;
      top = y - height / 2;
    }
  } else if (hasExplicitCenter) {
    left = cxInput - width / 2;
    top = cyInput - height / 2;
  }

  return {
    label,
    score,
    left,
    top,
    width,
    height,
    cx: left + width / 2,
    cy: top + height / 2,
  };
}

// Fit an image of imageWidth x imageHeight inside containerWidth x containerHeight,
// preserving aspect ratio and centering it. Returns pixel coordinates in the container.
export function fitImageRect(containerWidth, containerHeight, imageWidth, imageHeight) {
  const cw = toFinite(containerWidth);
  const ch = toFinite(containerHeight);
  const iw = toFinite(imageWidth);
  const ih = toFinite(imageHeight);
  if (cw === null || ch === null || iw === null || ih === null || cw <= 0 || ch <= 0 || iw <= 0 || ih <= 0) {
    return { x: 0, y: 0, width: 0, height: 0, scale: 0 };
  }
  const scale = Math.min(cw / iw, ch / ih);
  const width = iw * scale;
  const height = ih * scale;
  return {
    x: (cw - width) / 2,
    y: (ch - height) / 2,
    width,
    height,
    scale,
  };
}

export function computeCenter(box) {
  const source = box && typeof box === 'object' ? box : {};
  const left = toFinite(source.left);
  const top = toFinite(source.top);
  const width = toFinite(source.width);
  const height = toFinite(source.height);
  if (left !== null && top !== null && width !== null && height !== null) {
    return { cx: left + width / 2, cy: top + height / 2 };
  }
  const normalized = normalizeDetection(source);
  return { cx: normalized.cx, cy: normalized.cy };
}

// Map a detection in image pixel coordinates onto the container overlay rectangle.
export function mapBoxToOverlay(box, imageSize, rect) {
  const source = box && typeof box === 'object' ? box : {};
  const normalized =
    toFinite(source.left) !== null &&
    toFinite(source.top) !== null &&
    toFinite(source.width) !== null &&
    toFinite(source.height) !== null
      ? source
      : normalizeDetection(source);
  const frame = rect && typeof rect === 'object' ? rect : { x: 0, y: 0, scale: 0 };
  const ox = toFinite(frame.x) ?? 0;
  const oy = toFinite(frame.y) ?? 0;
  const scale = toFinite(frame.scale) ?? 0;
  // imageSize is accepted for callers passing explicit source dimensions; coordinates are
  // already in image pixels, so only rect position/scale applies.
  void imageSize;
  const left = ox + normalized.left * scale;
  const top = oy + normalized.top * scale;
  const width = normalized.width * scale;
  const height = normalized.height * scale;
  const center = computeCenter({ left, top, width, height });
  return {
    label: normalized.label ?? 'unknown',
    score: normalized.score ?? 0,
    left,
    top,
    width,
    height,
    cx: center.cx,
    cy: center.cy,
  };
}

// Decide the visible status: live, stale, no frame, monitor off, or disconnected.
export function resolveVisionState(status, options = {}) {
  const staleAfterMs = toFinite(options.staleAfterMs) ?? STALE_AFTER_MS;
  const nowMs = toFinite(options.nowMs);
  const lastReceivedAt = toFinite(options.lastReceivedAt);

  if (!status || typeof status !== 'object') {
    return {
      kind: 'no-image',
      label: '未接続',
      tone: 'warn',
      detail: '映像 API から応答がありません',
      showImage: false,
    };
  }
  const monitor = status.monitor === undefined ? true : Boolean(status.monitor);
  if (!monitor) {
    return {
      kind: 'no-monitor',
      label: '停止中',
      tone: 'idle',
      detail: '認識モニターを停止しています（カメラ配信を有効にしてください）',
      showImage: false,
    };
  }

  const hasFrame = Boolean(status.has_frame);
  if (!hasFrame) {
    return {
      kind: 'no-image',
      label: '映像待ち',
      tone: 'warn',
      detail: 'カメラ配信を待っています',
      showImage: false,
    };
  }

  const frameAge = toFinite(status.frame_age_ms);
  const stale =
    Boolean(status.stale) ||
    (frameAge !== null && frameAge > staleAfterMs) ||
    (nowMs !== null && lastReceivedAt !== null && nowMs - lastReceivedAt > staleAfterMs);
  if (stale) {
    const detail = frameAge !== null ? `最終受信 ${age(frameAge)} 前` : '映像が更新されていません';
    return {
      kind: 'stale',
      label: '古い',
      tone: 'bad',
      detail,
      showImage: true,
    };
  }
  return {
    kind: 'live',
    label: '受信中',
    tone: 'ok',
    detail: '',
    showImage: true,
  };
}

// Build the complete overlay model for the current status and viewport size.
export function buildVisionOverlay(status, viewport, options = {}) {
  const view = viewport && typeof viewport === 'object' ? viewport : {};
  const viewW = toFinite(view.width) ?? 0;
  const viewH = toFinite(view.height) ?? 0;
  const state = resolveVisionState(status, options);

  const explicitImage = options.imageSize && typeof options.imageSize === 'object'
    ? options.imageSize
    : null;
  const imageWidth = firstFinite(
    explicitImage?.width,
    status?.width,
  );
  const imageHeight = firstFinite(
    explicitImage?.height,
    status?.height,
  );
  const imageSize = {
    width: imageWidth !== null && imageWidth > 0 ? imageWidth : 0,
    height: imageHeight !== null && imageHeight > 0 ? imageHeight : 0,
  };
  const rect = fitImageRect(viewW, viewH, imageSize.width, imageSize.height);
  const hasGeometry = imageSize.width > 0 && imageSize.height > 0 && rect.scale > 0;
  const visible = state.showImage && hasGeometry;

  const detections = Array.isArray(status?.detections) ? status.detections : [];
  const boxes =
    visible && detections.length > 0
      ? detections.map((detection) =>
          mapBoxToOverlay(normalizeDetection(detection), imageSize, rect),
        )
      : [];

  return {
    state,
    imageSize,
    rect,
    boxes,
    visible,
  };
}

function measureStage(stageEl) {
  if (!stageEl) return { width: 0, height: 0 };
  const width = toFinite(stageEl.clientWidth);
  const height = toFinite(stageEl.clientHeight);
  if (width !== null && height !== null && width > 0 && height > 0) {
    return { width, height };
  }
  if (typeof stageEl.getBoundingClientRect === 'function') {
    const rect = stageEl.getBoundingClientRect();
    return { width: toFinite(rect.width) ?? 0, height: toFinite(rect.height) ?? 0 };
  }
  return { width: 0, height: 0 };
}

export function createVisionDebug({
  rootEl,
  stageEl,
  frameEl,
  imageEl,
  overlayEl,
  emptyEl,
  emptyTitleEl,
  emptyDetailEl,
  staleBannerEl,
  badgeEl,
  metaEl,
  countEl,
  fpsEl,
  ageEl: ageElLabel,
  resEl,
  toggleEl,
  openButtonEl,
  closeButtonEl,
  onBeforeOpen,
  onAfterClose,
  onToggleMonitor,
  onNotice,
  pollIntervalMs = POLL_MS,
  createElement = (tag) => document.createElement(tag),
  fetchStatus = () => getJson('/api/vision'),
  now = () => Date.now(),
}) {
  let open = false;
  let current = null;
  let lastReceivedAt = null;
  let pollTimer = null;
  let retryTimer = null;
  let polling = false;
  let streamSrc = '';
  let streaming = false;
  let streamFailed = false;
  let overlayKey = '';

  function currentImageSize() {
    const width = firstFinite(imageEl?.naturalWidth, current?.width);
    const height = firstFinite(imageEl?.naturalHeight, current?.height);
    // Prefer status dimensions when present: detections are in that pixel space.
    const statusWidth = firstFinite(current?.width);
    const statusHeight = firstFinite(current?.height);
    return {
      width: statusWidth !== null && statusWidth > 0 ? statusWidth : width ?? 0,
      height: statusHeight !== null && statusHeight > 0 ? statusHeight : height ?? 0,
    };
  }

  function clearStream() {
    streaming = false;
    streamSrc = '';
    if (retryTimer !== null) {
      clearTimeout(retryTimer);
      retryTimer = null;
    }
    if (imageEl) {
      imageEl.removeAttribute('src');
      imageEl.hidden = true;
    }
  }

  function scheduleStreamRetry() {
    if (!open || retryTimer !== null) return;
    retryTimer = setTimeout(() => {
      retryTimer = null;
      if (!open) return;
      render();
    }, STREAM_RETRY_MS);
  }

  function ensureStream(state) {
    if (!imageEl) return;
    if (!open || !state.showImage) {
      clearStream();
      return;
    }
    if (streamFailed) {
      imageEl.hidden = true;
      scheduleStreamRetry();
      return;
    }
    if (streaming) return;
    const base = typeof current?.stream_url === 'string' && current.stream_url
      ? current.stream_url
      : '/api/vision.mjpg';
    streamSrc = `${base}?debug=${now()}`;
    streaming = true;
    imageEl.hidden = false;
    imageEl.src = streamSrc;
  }

  function clearOverlay() {
    overlayKey = '';
    if (!overlayEl) return;
    if (typeof overlayEl.replaceChildren === 'function') {
      overlayEl.replaceChildren();
    } else if ('children' in overlayEl) {
      overlayEl.children = [];
    }
  }

  function renderBoxes(boxes) {
    if (!overlayEl) return;
    const key = boxes
      .map((box) => `${box.label}:${box.score}:${box.left}:${box.top}:${box.width}:${box.height}`)
      .join('|');
    if (key === overlayKey) return;
    overlayKey = key;
    if (key === '') {
      clearOverlay();
      return;
    }
    if (typeof overlayEl.replaceChildren === 'function') {
      overlayEl.replaceChildren();
    } else if ('children' in overlayEl) {
      overlayEl.children = [];
    }
    boxes.forEach((box) => {
      const el = createElement('div');
      el.className = 'vdbg-box';
      el.style.left = `${box.left}px`;
      el.style.top = `${box.top}px`;
      el.style.width = `${box.width}px`;
      el.style.height = `${box.height}px`;
      el.dataset.label = box.label;
      el.title = `${box.label} ${percent(box.score)} (中心 ${Math.round(box.cx)}, ${Math.round(box.cy)})`;

      const tag = createElement('span');
      tag.className = 'vdbg-box-label';
      tag.textContent = `${box.label} ${percent(box.score)}`;

      const center = createElement('span');
      center.className = 'vdbg-center';
      center.style.left = `${box.cx - box.left}px`;
      center.style.top = `${box.cy - box.top}px`;
      center.setAttribute('aria-hidden', 'true');
      const dot = createElement('i');
      center.append(dot);

      el.append(tag, center);
      overlayEl.append(el);
    });
  }

  function render() {
    const state = resolveVisionState(current, {
      nowMs: now(),
      lastReceivedAt,
      staleAfterMs: STALE_AFTER_MS,
    });
    const viewport = measureStage(stageEl);
    const imageSize = currentImageSize();
    const model = buildVisionOverlay(current, viewport, {
      nowMs: now(),
      lastReceivedAt,
      staleAfterMs: STALE_AFTER_MS,
      imageSize,
    });

    const streamBroken = state.showImage && streamFailed;
    const visible = model.visible && !streamBroken;

    if (badgeEl) {
      badgeEl.textContent = streamBroken ? '再接続中' : model.state.label;
      badgeEl.dataset.tone = streamBroken ? 'warn' : model.state.tone;
    }

    if (frameEl) {
      frameEl.hidden = !visible;
      if (visible) {
        frameEl.style.left = `${model.rect.x}px`;
        frameEl.style.top = `${model.rect.y}px`;
        frameEl.style.width = `${model.rect.width}px`;
        frameEl.style.height = `${model.rect.height}px`;
        frameEl.classList.toggle('is-stale', state.kind === 'stale');
      } else {
        frameEl.classList.remove('is-stale');
      }
    }

    if (emptyEl) {
      emptyEl.hidden = visible;
      if (emptyTitleEl) {
        emptyTitleEl.textContent = streamBroken
          ? '映像ストリームに接続できません'
          : state.kind === 'no-image'
            ? '映像がありません'
            : model.state.label === '停止中'
              ? '認識モニター停止中'
              : '映像がありません';
      }
      if (emptyDetailEl) {
        emptyDetailEl.textContent = streamBroken
          ? '自動で再接続しています'
          : model.state.detail || 'カメラ配信を待っています';
      }
    }

    if (staleBannerEl) {
      const stale = state.kind === 'stale';
      staleBannerEl.hidden = !stale;
      if (stale) {
        staleBannerEl.textContent = model.state.detail
          ? `映像が古い — ${model.state.detail}`
          : '映像が古い';
      }
    }

    renderBoxes(visible ? model.boxes : []);

    const count = Array.isArray(current?.detections)
      ? current.detections.length
      : Number.isFinite(current?.detection_count)
        ? current.detection_count
        : 0;
    if (countEl) countEl.textContent = `${count} 件`;
    if (fpsEl) {
      fpsEl.textContent = Number.isFinite(current?.fps) ? current.fps.toFixed(1) : '—';
    }
    if (ageElLabel) {
      ageElLabel.textContent =
        current?.frame_age_ms === null || current?.frame_age_ms === undefined
          ? '—'
          : age(current.frame_age_ms);
    }
    if (resEl) {
      resEl.textContent =
        imageSize.width > 0 && imageSize.height > 0
          ? `${Math.round(imageSize.width)}×${Math.round(imageSize.height)}`
          : '—';
    }
    if (metaEl) {
      const parts = [];
      if (current?.frame_id) parts.push(String(current.frame_id));
      if (current?.detection_age_ms !== null && current?.detection_age_ms !== undefined) {
        parts.push(`推論 ${age(current.detection_age_ms)} 前`);
      }
      if (state.kind === 'live' && !streamBroken) parts.push('ライブ');
      else if (state.kind === 'stale') parts.push('古い映像');
      metaEl.textContent = parts.length > 0 ? parts.join(' / ') : '—';
    }
    if (toggleEl) {
      const monitor = current ? current.monitor !== false : false;
      toggleEl.setAttribute('aria-checked', String(monitor));
    }

    if (streamBroken) clearOverlay();
    ensureStream(state);
  }

  async function poll() {
    if (!open || polling) return;
    polling = true;
    try {
      const status = await fetchStatus();
      if (!open) return;
      current = status;
      lastReceivedAt = now();
      render();
    } catch {
      // Keep the last frame visible so stale handling can flag it instead of flashing empty.
      if (open) render();
    } finally {
      polling = false;
    }
  }

  function openView() {
    if (open) return;
    open = true;
    overlayKey = '';
    streamFailed = false;
    if (rootEl) rootEl.hidden = false;
    if (openButtonEl) {
      openButtonEl.setAttribute('aria-pressed', 'true');
      openButtonEl.classList.add('is-active');
    }
    onBeforeOpen?.();
    render();
    void poll();
    pollTimer = setInterval(() => {
      void poll();
    }, pollIntervalMs);
  }

  function closeView() {
    if (!open) return;
    open = false;
    if (pollTimer !== null) {
      clearInterval(pollTimer);
      pollTimer = null;
    }
    clearStream();
    if (imageEl) imageEl.hidden = true;
    if (overlayEl) {
      if (typeof overlayEl.replaceChildren === 'function') overlayEl.replaceChildren();
      else if ('children' in overlayEl) overlayEl.children = [];
    }
    clearOverlay();
    if (rootEl) rootEl.hidden = true;
    if (openButtonEl) {
      openButtonEl.setAttribute('aria-pressed', 'false');
      openButtonEl.classList.remove('is-active');
    }
    onAfterClose?.();
  }

  function toggle() {
    if (open) closeView();
    else openView();
  }

  function relayout() {
    if (open) render();
  }

  if (imageEl) {
    imageEl.addEventListener('load', () => {
      streamFailed = false;
      if (open) render();
    });
    imageEl.addEventListener('error', () => {
      if (!open) return;
      streaming = false;
      streamFailed = true;
      imageEl.removeAttribute('src');
      imageEl.hidden = true;
      onNotice?.('認識映像ストリームが途切れました。再接続します', 'warn');
      render();
    });
  }

  if (openButtonEl) openButtonEl.addEventListener('click', openView);
  if (closeButtonEl) closeButtonEl.addEventListener('click', closeView);
  if (toggleEl) {
    toggleEl.addEventListener('click', () => {
      if (typeof onToggleMonitor === 'function') onToggleMonitor();
    });
  }

  if (typeof ResizeObserver === 'function' && stageEl) {
    new ResizeObserver(relayout).observe(stageEl);
  }
  if (typeof window !== 'undefined' && typeof window.addEventListener === 'function') {
    window.addEventListener('resize', relayout);
  }

  return {
    open: openView,
    close: closeView,
    toggle,
    poll,
    relayout,
    isOpen: () => open,
    get: () => current,
  };
}
