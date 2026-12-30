// SPDX-License-Identifier: MIT
'use strict';

import { clock } from './format.js';
import { animateToastEnter, createToastProgressBar } from './motion_kit.js';

const MAX_ENTRIES = 120;
const MAX_TOASTS = 3;
const TOAST_MS = 4200;
const UNDO_TOAST_MS = 9000;

export function createEventLog({
  listEl,
  toastsEl,
  clearButton,
  filterAllButton,
  filterWarnButton,
}) {
  const entries = [];
  let warnOnly = false;

  // Auto-scroll only when already at the bottom.
  function followingLatest() {
    return listEl.scrollHeight - listEl.scrollTop - listEl.clientHeight < 24;
  }

  function visibleEntries() {
    if (!warnOnly) return entries;
    return entries.filter((entry) => entry.kind === 'warn' || entry.kind === 'error');
  }

  function render(follow) {
    listEl.replaceChildren();
    const list = visibleEntries();
    if (list.length === 0) {
      const empty = document.createElement('li');
      empty.className = 'event-empty';
      empty.textContent = warnOnly ? '警告・エラーはありません' : 'イベントはまだありません';
      listEl.append(empty);
      return;
    }
    list.forEach((entry) => {
      const item = document.createElement('li');
      item.className = `event event-${entry.kind}`;
      const time = document.createElement('time');
      time.textContent = clock(entry.at);
      const text = document.createElement('span');
      text.textContent = entry.text;
      item.append(time, text);
      listEl.append(item);
    });
    if (follow) listEl.scrollTop = listEl.scrollHeight;
  }

  function setFilter(nextWarnOnly) {
    warnOnly = Boolean(nextWarnOnly);
    if (filterAllButton) {
      filterAllButton.classList.toggle('is-active', !warnOnly);
      filterAllButton.setAttribute('aria-pressed', String(!warnOnly));
    }
    if (filterWarnButton) {
      filterWarnButton.classList.toggle('is-active', warnOnly);
      filterWarnButton.setAttribute('aria-pressed', String(warnOnly));
    }
    render(true);
  }

  function add(kind, text) {
    const follow = followingLatest();
    entries.push({ kind, text, at: new Date() });
    if (entries.length > MAX_ENTRIES) entries.shift();
    render(follow);
  }

  function toast(kind, text, action) {
    while (toastsEl.children.length >= MAX_TOASTS) {
      toastsEl.firstElementChild?.remove();
    }
    const node = document.createElement('p');
    node.className = `toast toast-${kind}`;
    node.setAttribute('role', kind === 'error' ? 'alert' : 'status');
    const label = document.createElement('span');
    label.className = 'toast-text';
    label.textContent = text;
    node.append(label);

    let timer = null;
    const totalMs = action ? UNDO_TOAST_MS : TOAST_MS;
    let remaining = totalMs;
    let startedAt = Date.now();
    let progress = null;
    const dismiss = () => {
      if (timer !== null) clearTimeout(timer);
      timer = null;
      node.remove();
    };
    const startTimer = () => {
      if (timer !== null) clearTimeout(timer);
      startedAt = Date.now();
      progress?.resume();
      timer = setTimeout(dismiss, Math.max(400, remaining));
    };
    const pauseTimer = () => {
      if (timer === null) return;
      clearTimeout(timer);
      timer = null;
      remaining -= Date.now() - startedAt;
      progress?.pause();
    };
    node.addEventListener('pointerenter', pauseTimer);
    node.addEventListener('pointerleave', startTimer);
    node.addEventListener('focusin', pauseTimer);
    node.addEventListener('focusout', startTimer);

    if (action) {
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'toast-action';
      button.textContent = action.label;
      button.addEventListener('click', () => {
        dismiss();
        action.onClick();
      });
      node.append(button);
    }

    const closeBtn = document.createElement('button');
    closeBtn.type = 'button';
    closeBtn.className = 'toast-close';
    closeBtn.setAttribute('aria-label', '通知を閉じる');
    closeBtn.textContent = '×';
    closeBtn.addEventListener('click', dismiss);
    node.append(closeBtn);

    toastsEl.append(node);
    animateToastEnter(node);
    progress = createToastProgressBar(node, totalMs);
    startTimer();
  }

  function report(kind, text) {
    add(kind, text);
    toast(kind, text);
  }

  clearButton.addEventListener('click', () => {
    entries.length = 0;
    render(false);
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
  };
}
