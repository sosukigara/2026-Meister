// SPDX-License-Identifier: MIT
'use strict';

import { getJson, postJson } from './api.js';

const AUTO_DL_STORAGE_KEY = 'meister.rosbag.autoDownload';

function formatDuration(sec) {
  const total = Math.max(0, Math.floor(sec));
  const m = String(Math.floor(total / 60)).padStart(2, '0');
  const s = String(total % 60).padStart(2, '0');
  return `${m}:${s}`;
}

function formatBytes(bytes) {
  if (!Number.isFinite(bytes) || bytes <= 0) return '0 KB';
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(0)} KB`;
  if (bytes < 1024 * 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(1)} MB`;
  return `${(bytes / (1024 * 1024 * 1024)).toFixed(2)} GB`;
}

function formatMtime(mtimeSec) {
  if (!Number.isFinite(mtimeSec) || mtimeSec <= 0) return '';
  const d = new Date(mtimeSec * 1000);
  const pad = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}`;
}

function buildDownloadUrl(name) {
  return `/api/rosbag/download/${encodeURIComponent(name)}.tar`;
}

// Hands off directly to the browser / Android DownloadManager so large bags
// save reliably into the device Downloads folder even in the background.
function triggerNativeDownload(name) {
  if (!name) return;
  const link = document.createElement('a');
  link.href = buildDownloadUrl(name);
  link.download = `${name}.tar`;
  link.rel = 'noopener';
  link.style.display = 'none';
  document.body.append(link);
  link.click();
  link.remove();
}

export function createRosbagControl({
  buttonEl,
  labelEl,
  listOpenEl,
  dialogEl,
  dialogCloseEl,
  refreshEl,
  listEl,
  statusEl,
  autoDlEl,
  onNotice,
}) {
  let state = { available: false, recording: false };
  let polling = false;
  let inFlight = false;
  let stateSeq = 0;
  let loadSeq = 0;
  let lastReportedError = '';

  let autoDownload = true;
  try {
    const savedPref = window.localStorage?.getItem(AUTO_DL_STORAGE_KEY);
    if (savedPref === '0') autoDownload = false;
  } catch {
    // Ignore storage access errors in private browsing.
  }
  if (autoDlEl) {
    autoDlEl.checked = autoDownload;
    autoDlEl.addEventListener('change', () => {
      autoDownload = Boolean(autoDlEl.checked);
      try {
        window.localStorage?.setItem(AUTO_DL_STORAGE_KEY, autoDownload ? '1' : '0');
      } catch {
        // Ignore storage errors.
      }
    });
  }

  function setDialogStatus(text, tone = '') {
    if (!statusEl) return;
    statusEl.textContent = text;
    if (tone) statusEl.dataset.tone = tone;
    else delete statusEl.dataset.tone;
  }

  function renderBagList(bags) {
    if (!listEl) return;
    listEl.replaceChildren();
    if (!Array.isArray(bags) || bags.length === 0) {
      const empty = document.createElement('li');
      empty.className = 'maps-empty';
      empty.textContent = '保存された ROSBAG はまだありません';
      listEl.append(empty);
      return;
    }
    bags.forEach((bag) => {
      if (!bag || !bag.name) return;
      const item = document.createElement('li');
      item.className = 'maps-row';

      const ident = document.createElement('div');
      ident.className = 'maps-ident';
      const title = document.createElement('span');
      title.className = 'maps-name';
      title.textContent = bag.name;
      ident.append(title);

      const meta = document.createElement('span');
      meta.className = 'maps-meta';
      const parts = [formatBytes(bag.size_bytes || 0)];
      if (Number.isFinite(bag.file_count)) parts.push(`${bag.file_count}ファイル`);
      const ts = formatMtime(bag.mtime_sec);
      if (ts) parts.push(ts);
      if (bag.recording) parts.push('録画中');
      meta.textContent = parts.join(' · ');
      ident.append(meta);

      if (bag.recording) {
        const busy = document.createElement('button');
        busy.type = 'button';
        busy.className = 'btn btn-ghost btn-xs';
        busy.textContent = '録画中';
        busy.disabled = true;
        item.append(ident, busy);
      } else {
        const dl = document.createElement('a');
        dl.className = 'btn btn-primary btn-xs';
        dl.href = bag.download_url || buildDownloadUrl(bag.name);
        dl.download = `${bag.name}.tar`;
        dl.rel = 'noopener';
        dl.textContent = 'DL';
        dl.addEventListener('click', () => {
          onNotice?.(`ダウンロード開始: ${bag.name}.tar (${formatBytes(bag.size_bytes || 0)})`, 'info');
        });
        item.append(ident, dl);
      }

      listEl.append(item);
    });
  }

  async function refreshList() {
    if (!listEl) return;
    const seq = ++loadSeq;
    if (refreshEl) refreshEl.disabled = true;
    setDialogStatus('読み込み中…');
    try {
      const payload = await getJson('/api/rosbag/list');
      if (seq !== loadSeq) return;
      const bags = Array.isArray(payload?.bags) ? payload.bags : [];
      renderBagList(bags);
      setDialogStatus(`${bags.length} 件の ROSBAG`, 'ok');
    } catch (error) {
      if (seq !== loadSeq) return;
      renderBagList([]);
      setDialogStatus(`取得できません: ${error.message}`, 'error');
    } finally {
      if (seq === loadSeq && refreshEl) {
        refreshEl.disabled = false;
      }
    }
  }

  function openList() {
    if (!dialogEl || dialogEl.open) return;
    dialogEl.showModal();
    refreshList();
  }

  function render(next) {
    state = next || { available: false, recording: false };
    const available = Boolean(state.available);
    const recording = Boolean(state.recording);

    buttonEl.disabled = !available || inFlight;
    if (listOpenEl) listOpenEl.disabled = !available;
    buttonEl.classList.toggle('is-recording', recording);
    buttonEl.setAttribute('aria-pressed', String(recording));

    if (!available) {
      labelEl.textContent = '録画不可';
      buttonEl.title = 'ROSBAG 録画機能は未接続です';
    } else if (recording) {
      const dur = formatDuration(state.elapsed_sec || 0);
      const sz = formatBytes(state.size_bytes || 0);
      labelEl.textContent = `REC ${dur} · ${sz}`;
      buttonEl.title = `録画中: ROSBAG/${state.active_bag || ''}（クリックまたは R で停止）`;
    } else {
      labelEl.textContent = '録画';
      const last = state.last_bag ? `（前回: ${state.last_bag}）` : '';
      buttonEl.title = `ROSBAG 録画を開始 -> ROSBAG/ (R)${last}`;
    }

    if (state.last_error && state.last_error !== lastReportedError) {
      lastReportedError = state.last_error;
      onNotice?.(`ROSBAG エラー: ${state.last_error}`, 'error');
    }
  }

  async function poll() {
    if (document.hidden || polling) return;
    polling = true;
    const seq = stateSeq;
    try {
      const payload = await getJson('/api/rosbag/status');
      if (seq === stateSeq) render(payload);
    } catch {
      // Offline banner is handled by api.js.
    } finally {
      polling = false;
    }
  }

  async function toggle() {
    if (inFlight || !state.available) return;
    inFlight = true;
    stateSeq += 1;
    buttonEl.disabled = true;
    const stopping = Boolean(state.recording);
    let renderedFromRes = false;
    try {
      if (stopping) {
        const res = await postJson('/api/rosbag/stop', {}, 15000);
        inFlight = false;
        if (res?.rosbag) {
          render(res.rosbag);
          renderedFromRes = true;
        }
        const saved = res?.rosbag?.last_bag || '';
        const sz = formatBytes(res?.rosbag?.size_bytes || 0);
        if (saved && autoDownload) {
          triggerNativeDownload(saved);
          onNotice?.(`ROSBAG を保存し、ダウンロードを開始しました: ${saved}.tar (${sz})`, 'ok');
        } else {
          onNotice?.(`ROSBAG 録画を保存しました: ROSBAG/${saved} (${sz})`, 'ok');
        }
        if (dialogEl?.open) {
          refreshList();
        }
      } else {
        const res = await postJson('/api/rosbag/start', {}, 10000);
        inFlight = false;
        if (res?.rosbag) {
          render(res.rosbag);
          renderedFromRes = true;
        }
        const name = res?.rosbag?.active_bag || '';
        onNotice?.(`ROSBAG 録画を開始しました: ROSBAG/${name}`, 'info');
      }
    } catch (error) {
      onNotice?.(`ROSBAG 操作失敗: ${error.message}`, 'error');
    } finally {
      inFlight = false;
      if (!renderedFromRes) {
        render(state);
      }
      await poll();
    }
  }

  buttonEl.addEventListener('click', toggle);
  listOpenEl?.addEventListener('click', openList);
  dialogCloseEl?.addEventListener('click', () => dialogEl?.close());
  refreshEl?.addEventListener('click', refreshList);
  dialogEl?.addEventListener('click', (event) => {
    if (event.target === dialogEl) dialogEl.close();
  });

  return { poll, toggle, openList, refreshList };
}
