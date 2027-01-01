// SPDX-License-Identifier: MIT

import { deleteJson, getJson } from './api.js';
import { createEmptyState } from './empty_state.js';

export function createMapsDialog({
  dialogEl,
  openEl,
  closeEl,
  refreshEl,
  listEl,
  statusEl,
  onNotice,
}) {
  let loadSeq = 0;

  function setStatus(text, tone = '') {
    statusEl.textContent = text;
    if (tone) { statusEl.dataset.tone = tone; }
    else { delete statusEl.dataset.tone; }
  }

  function render(maps) {
    listEl.replaceChildren();
    if (!Array.isArray(maps) || maps.length === 0) {
      const empty = document.createElement('li');
      empty.className = 'maps-empty';
      empty.append(createEmptyState({ title: '保存された地図はまだありません', icon: 'map', bare: true }));
      listEl.append(empty);
      return;
    }
    for (const entry of maps) {
      const name = typeof entry === 'string' ? entry : entry.name;
      if (!name) { continue; }
      const item = document.createElement('li');
      item.className = 'maps-row';

      const ident = document.createElement('div');
      ident.className = 'maps-ident';
      const title = document.createElement('span');
      title.className = 'maps-name';
      title.textContent = name;
      ident.append(title);

      if (entry && typeof entry === 'object' && entry.mtime) {
        const meta = document.createElement('span');
        meta.className = 'maps-meta';
        meta.textContent = String(entry.mtime);
        ident.append(meta);
      }

      const actions = document.createElement('div');
      actions.className = 'maps-row-actions';

      const cancel = document.createElement('button');
      cancel.type = 'button';
      cancel.className = 'btn btn-ghost btn-xs maps-cancel';
      cancel.textContent = 'キャンセル';
      cancel.hidden = true;

      const del = document.createElement('button');
      del.type = 'button';
      del.className = 'btn btn-danger maps-delete';
      del.textContent = '削除';
      let armed = false;

      const disarm = () => {
        armed = false;
        del.textContent = '削除';
        del.removeAttribute('aria-label');
        cancel.hidden = true;
      };

      cancel.addEventListener('click', disarm);

      del.addEventListener('click', async () => {
        if (!armed) {
          armed = true;
          del.textContent = '本当に削除';
          del.setAttribute('aria-label', `地図「${name}」を本当に削除する`);
          cancel.hidden = false;
          return;
        }
        del.disabled = true;
        cancel.disabled = true;
        try {
          await deleteJson(`/api/maps/${encodeURIComponent(name)}`);
          onNotice?.(`地図 ${name} を削除しました`, 'info');
          await refresh();
        } catch (error) {
          onNotice?.(`地図を削除できません: ${error.message}`, 'error');
          del.disabled = false;
          cancel.disabled = false;
          disarm();
        }
      });

      actions.append(cancel, del);
      item.append(ident, actions);
      listEl.append(item);
    }
  }

  function renderError(message) {
    listEl.replaceChildren();
    const row = document.createElement('li');
    row.className = 'maps-empty';
    const retry = document.createElement('button');
    retry.type = 'button';
    retry.className = 'btn btn-tonal btn-xs';
    retry.textContent = '再試行';
    retry.addEventListener('click', () => refresh());
    row.append(createEmptyState({
      title: '地図一覧を読み込めません',
      text: message,
      icon: 'map',
      action: retry,
      bare: true,
    }));
    listEl.append(row);
  }

  async function refresh() {
    const seq = ++loadSeq;
    refreshEl.disabled = true;
    setStatus('読み込み中…');
    try {
      const payload = await getJson('/api/maps');
      if (seq !== loadSeq) { return; }
      const maps = Array.isArray(payload?.maps) ? payload.maps : [];
      render(maps);
      setStatus(`${maps.length} 件の保存済み地図`, 'ok');
    } catch (error) {
      if (seq !== loadSeq) { return; }
      renderError(error.message);
      setStatus(`取得できません: ${error.message}`, 'error');
    } finally {
      if (seq === loadSeq) {
        refreshEl.disabled = false;
      }
    }
  }

  function open() {
    if (dialogEl.open) { return; }
    dialogEl.showModal();
    refresh();
  }

  openEl.addEventListener('click', open);
  closeEl.addEventListener('click', () => dialogEl.close());
  refreshEl.addEventListener('click', refresh);
  dialogEl.addEventListener('click', (event) => {
    if (event.target === dialogEl) { dialogEl.close(); }
  });

  return { open, refresh };
}
