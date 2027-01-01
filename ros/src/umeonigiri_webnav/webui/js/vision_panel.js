// SPDX-License-Identifier: MIT

import { getJson, postJson } from './api.js';
import { createEmptyState } from './empty_state.js';
import { age, percent, pixels } from './format.js';

const STREAM_URL = '/api/vision.mjpg';
const RETRY_MS = 3000;
const STALL_MS = 4000;
const STALL_MAX_MS = 30000;

export function createVisionPanel({
  stageEl,
  imageEl,
  emptyEl,
  emptyTitleEl,
  emptyDetailEl,
  badgeEl,
  fpsEl,
  ageEl,
  sizeEl,
  countEl,
  listEl,
  sourceEl,
  toggleEl,
  expandEl,
  dialogEl,
  dialogImgEl,
  dialogCloseEl,
  onState,
  onNotice,
}) {
  let current = null;
  let streaming = false;
  let dialogOpen = false;
  let retryTimer = null;
  let polling = false;
  let repollRequested = false;
  let detectionsKey = null;
  let streamStartedAt = 0;
  let stallRetryMs = STALL_MS;
  let stallNotified = false;
  // vision_listener subscribes to /detection_image on demand when an image
  // endpoint is requested, so an active publisher must open the stream before
  // has_frame turns true.
  function shouldStreamStatus(status) {
    return Boolean(status?.monitor && (status.has_frame || status.publishers?.detection_image));
  }

  let pageLoaded = document.readyState === 'complete';
  if (!pageLoaded) {
    window.addEventListener('load', () => {
      pageLoaded = true;
      ensureStream(shouldStreamStatus(current));
    }, { once: true });
  }

  function ensureStream(shouldStream) {
    const active = Boolean(shouldStream) && !dialogOpen;
    if (!pageLoaded) { return; }
    if (retryTimer !== null) { return; }
    if (imageEl.naturalWidth > 0) {
      stallRetryMs = STALL_MS;
      stallNotified = false;
    }
    if (
      streaming &&
      active &&
      imageEl.naturalWidth === 0 &&
      Date.now() - streamStartedAt > stallRetryMs
    ) {
      if (!stallNotified) {
        onNotice('認識映像が止まったため再接続します', 'info');
        stallNotified = true;
      }
      stallRetryMs = Math.min(stallRetryMs * 2, STALL_MAX_MS);
      streaming = false;
    }
    if (active === streaming) { return; }
    streaming = active;
    if (active) {
      imageEl.hidden = false;
      streamStartedAt = Date.now();
      imageEl.src = `${STREAM_URL}?t=${streamStartedAt}`;
    } else {
      imageEl.removeAttribute('src');
      imageEl.hidden = true;
    }
  }

  let streamErrorCount = 0;

  imageEl.addEventListener('load', () => {
    streamErrorCount = 0;
    if (current?.monitor) {
      emptyEl.hidden = true;
    }
  });

  imageEl.addEventListener('error', () => {
    streaming = false;
    imageEl.hidden = true;
    imageEl.removeAttribute('src');
    if (retryTimer === null) {
      const delayMs = Math.min(30000, RETRY_MS * (2 ** Math.min(streamErrorCount, 4)));
      streamErrorCount += 1;
      retryTimer = setTimeout(() => {
        retryTimer = null;
        if (!document.hidden && current) {
          ensureStream(shouldStreamStatus(current));
        }
      }, delayMs);
    }
  });

  document.addEventListener('visibilitychange', () => {
    if (document.hidden) {
      if (retryTimer !== null) {
        clearTimeout(retryTimer);
        retryTimer = null;
      }
      streaming = false;
      imageEl.removeAttribute('src');
      imageEl.hidden = true;
      if (dialogEl?.open) { dialogEl.close(); }
      return;
    }
    if (current) {
      ensureStream(shouldStreamStatus(current));
    }
  });

  if (expandEl && dialogEl && dialogImgEl) {
    expandEl.addEventListener('click', () => {
      if (!shouldStreamStatus(current)) {
        onNotice('表示できる認識映像がまだありません', 'info');
        return;
      }
      dialogOpen = true;
      // Pause background MJPEG stream so only one server thread is held.
      ensureStream(false);
      dialogImgEl.src = `${STREAM_URL}?expand=${Date.now()}`;
      dialogEl.showModal();
    });
    const closeDialog = () => {
      dialogImgEl.removeAttribute('src');
      if (dialogEl.open) { dialogEl.close(); }
    };
    dialogCloseEl?.addEventListener('click', closeDialog);
    dialogEl.addEventListener('click', (event) => {
      if (event.target === dialogEl) { closeDialog(); }
    });
    dialogImgEl.addEventListener('error', () => {
      if (!dialogOpen) { return; }
      dialogImgEl.removeAttribute('src');
      onNotice('拡大表示の認識映像が途切れました', 'warn');
    });
    dialogEl.addEventListener('close', () => {
      dialogOpen = false;
      dialogImgEl.removeAttribute('src');
      if (!document.hidden && current) {
        ensureStream(shouldStreamStatus(current));
      }
    });
  }

  function renderDetections(status) {
    const detections = status.detections ?? [];
    const key = `${Boolean(status.monitor)}|${detections
      .map((d) => `${d.label},${percent(d.score)},${pixels(d.width)},${pixels(d.height)}`)
      .join(';')}`;
    if (key === detectionsKey) { return; }
    detectionsKey = key;

    listEl.replaceChildren();
    if (detections.length === 0) {
      if (!status.monitor) { return; }
      const item = document.createElement('li');
      item.className = 'detection detection-empty';
      item.append(createEmptyState({
        title: '検出なし',
        icon: null,
        bare: true,
      }));
      listEl.append(item);
      return;
    }
    for (const detection of detections) {
      const item = document.createElement('li');
      item.className = 'detection';
      const scoreRatio = Math.max(0, Math.min(1, Number(detection.score) || 0));
      item.style.setProperty('--conf', `${(scoreRatio * 100).toFixed(1)}%`);

      const label = document.createElement('span');
      label.className = 'detection-label';
      label.textContent = detection.label;
      const score = document.createElement('span');
      score.className = 'detection-score';
      score.textContent = percent(detection.score);
      const size = document.createElement('span');
      size.className = 'detection-size';
      size.textContent = `${pixels(detection.width)}×${pixels(detection.height)}`;
      item.append(label, score, size);
      listEl.append(item);
    }
  }

  function render(status) {
    current = status;
    const monitor = Boolean(status.monitor);
    const hasFrame = Boolean(status.has_frame);
    const stale = Boolean(status.stale);

    if (stageEl && hasFrame && status.width > 0 && status.height > 0) {
      const ratio = status.width / status.height;
      if (ratio >= 1.0 && ratio <= 2.4) {
        stageEl.style.aspectRatio = `${status.width} / ${status.height}`;
      }
    }

    let badge = '待機';
    let tone = 'idle';
    if (!monitor) {
      badge = '停止';
    } else if (!hasFrame) {
      badge = '映像待ち';
      tone = 'warn';
    } else if (stale) {
      badge = '古い';
      tone = 'bad';
    } else {
      badge = '受信中';
      tone = 'ok';
    }
    badgeEl.textContent = badge;
    badgeEl.dataset.tone = tone;

    fpsEl.textContent = Number.isFinite(status.fps) ? status.fps.toFixed(1) : '—';
    ageEl.textContent = status.frame_age_ms === null ? '—' : age(status.frame_age_ms);
    sizeEl.textContent = hasFrame ? `${pixels(status.width)}×${pixels(status.height)}` : '—';
    countEl.textContent = `${status.detection_count ?? 0} 件`;

    const publishers = status.publishers ?? {};
    const source = [`配信 ${publishers.detection_image ? 'あり' : 'なし'}`];
    if (status.frame_id) { source.push(status.frame_id); }
    if (status.detection_age_ms !== null && status.detection_age_ms !== undefined) {
      source.push(`推論 ${age(status.detection_age_ms)} 前`);
    }
    sourceEl.textContent = source.join(' / ');

    emptyEl.hidden = monitor && (hasFrame || (streaming && imageEl.naturalWidth > 0));
    emptyTitleEl.textContent = monitor ? '映像を待機中' : 'カメラ停止中';
    emptyDetailEl.textContent = monitor ? 'カメラ配信の開始を待っています' : '';
    emptyDetailEl.hidden = !monitor;
    const camMetaEl = fpsEl?.closest?.('.cam-meta');
    if (camMetaEl) { camMetaEl.hidden = !monitor; }
    if (stageEl) { stageEl.dataset.monitor = monitor ? 'on' : 'off'; }

    if (expandEl) { expandEl.disabled = !shouldStreamStatus(status); }
    if (!monitor && dialogEl?.open) {
      dialogImgEl?.removeAttribute('src');
      dialogEl.close();
    }

    renderDetections(status);
    ensureStream(shouldStreamStatus(status));
    imageEl.classList.toggle('is-stale', stale || !monitor);

    toggleEl.setAttribute('aria-checked', String(monitor));
    toggleEl.title = monitor
      ? '推論を止めて CPU を空けます'
      : '検出ノードの推論を再開します';

    onState(status);
  }

  async function poll(force = false) {
    if (document.hidden) { return; }
    if (polling) {
      if (force) { repollRequested = true; }
      return;
    }
    polling = true;
    try {
      render(await getJson('/api/vision'));
    } catch {
    } finally {
      polling = false;
      if (repollRequested) {
        repollRequested = false;
        poll();
      }
    }
  }

  toggleEl.addEventListener('click', async () => {
    const next = !(current?.monitor ?? false);
    toggleEl.disabled = true;
    try {
      await postJson('/api/vision', { enabled: next });
      onNotice(
        next
          ? '認識モニターを開始しました (検出ノードの推論が動きます)'
          : '認識モニターを停止しました (検出ノードの推論が止まります)',
        'info',
      );
    } catch (error) {
      onNotice(`認識モニターを切り替えられません: ${error.message}`, 'error');
    } finally {
      toggleEl.disabled = false;
      await poll(true);
    }
  });

  return { poll, get: () => current, toggle: () => toggleEl.click() };
}
