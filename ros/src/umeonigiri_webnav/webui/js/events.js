// SPDX-License-Identifier: MIT

import { clock } from './format.js';
import { createEmptyState } from './empty_state.js';
import { createNotificationStack } from './notification_stack.js';

const MAX_ENTRIES = 120;
const INITIAL_VISIBLE = 12;
const PAGE_STEP = 24;
const MAX_TOASTS = 3;
const TOAST_MS = 4200;
const UNDO_TOAST_MS = 9000;

export function createEventLog({
  listEl,
  toastsEl,
  clearButton,
  filterAllButton,
  filterWarnButton,
  onFilterChange,
}) {
  const entries = [];
  let warnOnly = false;
  let visibleLimit = INITIAL_VISIBLE;
  const notifications = createNotificationStack({
    containerEl: toastsEl,
    maxVisible: MAX_TOASTS,
    toastMs: TOAST_MS,
    undoMs: UNDO_TOAST_MS,
  });

  // Auto-scroll only when already at the bottom.
  function followingLatest() {
    return listEl.scrollHeight - listEl.scrollTop - listEl.clientHeight < 24;
  }

  function visibleEntries() {
    if (!warnOnly) { return entries; }
    return entries.filter((entry) => entry.kind === 'warn' || entry.kind === 'error');
  }

  function render(follow) {
    listEl.replaceChildren();
    const list = visibleEntries();
    if (list.length === 0) {
      const empty = document.createElement('li');
      empty.className = 'event-empty';
      empty.append(createEmptyState({
        title: warnOnly ? '警告・エラーはありません' : 'イベントはまだありません',
        icon: 'log',
        bare: true,
      }));
      listEl.append(empty);
      return;
    }
    const hiddenCount = Math.max(0, list.length - visibleLimit);
    if (hiddenCount > 0) {
      const moreRow = document.createElement('li');
      moreRow.className = 'event-more-row';
      const moreBtn = document.createElement('button');
      moreBtn.type = 'button';
      moreBtn.className = 'btn btn-ghost btn-xs event-more-btn';
      moreBtn.textContent = `さらに表示（残り ${hiddenCount} 件）`;
      moreBtn.addEventListener('click', () => {
        visibleLimit += PAGE_STEP;
        render(false);
      });
      moreRow.append(moreBtn);
      listEl.append(moreRow);
    }
    const slice = hiddenCount > 0 ? list.slice(hiddenCount) : list;
    slice.forEach((entry) => {
      const item = document.createElement('li');
      item.className = `event event-${entry.kind}`;
      const time = document.createElement('time');
      time.textContent = clock(entry.at);
      const text = document.createElement('span');
      text.textContent = entry.text;
      item.append(time, text);
      listEl.append(item);
    });
    if (follow) { listEl.scrollTop = listEl.scrollHeight; }
  }

  function setFilter(nextWarnOnly, { silent = false } = {}) {
    warnOnly = Boolean(nextWarnOnly);
    visibleLimit = INITIAL_VISIBLE;
    if (filterAllButton) {
      filterAllButton.classList.toggle('is-active', !warnOnly);
      filterAllButton.setAttribute('aria-pressed', String(!warnOnly));
    }
    if (filterWarnButton) {
      filterWarnButton.classList.toggle('is-active', warnOnly);
      filterWarnButton.setAttribute('aria-pressed', String(warnOnly));
    }
    render(true);
    if (!silent) { onFilterChange?.(warnOnly); }
  }

  function add(kind, text) {
    const follow = followingLatest();
    entries.push({ kind, text, at: new Date() });
    if (entries.length > MAX_ENTRIES) { entries.shift(); }
    render(follow);
  }

  function toast(kind, text, action) {
    notifications.push(kind, text, action);
  }

  function report(kind, text) {
    add(kind, text);
    toast(kind, text);
  }

  clearButton.addEventListener('click', () => {
    if (entries.length === 0) { return; }
    const snapshot = entries.slice();
    entries.length = 0;
    visibleLimit = INITIAL_VISIBLE;
    render(false);
    toast('warn', 'イベントログを消去しました', {
      label: '元に戻す',
      onClick: () => {
        entries.unshift(...snapshot);
        if (entries.length > MAX_ENTRIES) { entries.splice(0, entries.length - MAX_ENTRIES); }
        render(true);
      },
    });
  });
  filterAllButton?.addEventListener('click', () => setFilter(false));
  filterWarnButton?.addEventListener('click', () => setFilter(true));

  return {
    info: (text) => add('info', text),
    ok: (text) => add('ok', text),
    warn: (text) => report('warn', text),
    error: (text) => report('error', text),
    undoable: (text, label, onClick, kind = 'warn') => {
      add(kind, text);
      toast(kind, text, { label, onClick });
    },
    setFilter,
    isWarnOnly: () => warnOnly,
  };
}
