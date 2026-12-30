// SPDX-License-Identifier: MIT
// affectui-style Notification Stack: at most `maxVisible` notices, only the
// front notice exposed to assistive tech, hover/focus pausing, single-shot
// actions, and synchronous dismissal.

import { animateToastEnter, createToastProgressBar } from './motion_kit.js';

const KINDS = ['info', 'ok', 'warn', 'error'];

function detach(containerEl, node) {
  if (!node) { return; }
  if (typeof node.remove === 'function') {
    node.remove();
    return;
  }
  try {
    containerEl?.removeChild?.(node);
  } catch {
    // Node already detached.
  }
}

export function createNotificationStack({
  containerEl,
  maxVisible = 3,
  toastMs = 4200,
  undoMs = 9000,
} = {}) {
  // Ordered oldest -> newest. The newest notice is the "front" (depth 0).
  const notices = [];
  const limit = Number.isFinite(maxVisible) && maxVisible > 0 ? Math.floor(maxVisible) : 3;

  function cancelTimer(notice) {
    if (notice.timer !== null) {
      clearTimeout(notice.timer);
      notice.timer = null;
    }
    notice.progress?.pause?.();
  }

  function reindex() {
    const total = notices.length;
    for (let idx = 0; idx < total; idx += 1) {
      const notice = notices[idx];
      const depth = total - 1 - idx;
      notice.depth = depth;
      const node = notice.node;
      if (!node) { continue; }
      node.dataset.depth = String(depth);
      if (depth === 0) {
        node.setAttribute('role', notice.kind === 'error' ? 'alert' : 'status');
        node.removeAttribute('aria-hidden');
        node.removeAttribute('inert');
        for (const control of notice.controls) { control.removeAttribute('tabindex'); }
      } else {
        node.removeAttribute('role');
        node.setAttribute('aria-hidden', 'true');
        node.setAttribute('inert', '');
        for (const control of notice.controls) { control.setAttribute('tabindex', '-1'); }
      }
    }
  }

  function removeNotice(notice) {
    cancelTimer(notice);
    const idx = notices.indexOf(notice);
    if (idx >= 0) { notices.splice(idx, 1); }
    detach(containerEl, notice.node);
    reindex();
  }

  function startTimer(notice) {
    if (notice.timer !== null) { clearTimeout(notice.timer); }
    notice.startedAt = Date.now();
    notice.progress?.resume?.();
    notice.timer = setTimeout(() => {
      notice.timer = null;
      removeNotice(notice);
    }, Math.max(0, notice.remaining));
  }

  function pauseTimer(notice) {
    if (notice.timer === null) { return; }
    clearTimeout(notice.timer);
    notice.timer = null;
    notice.remaining = Math.max(0, notice.remaining - (Date.now() - notice.startedAt));
    notice.progress?.pause?.();
  }

  function push(kind, text, action) {
    if (!containerEl) { return null; }
    const normalizedKind = KINDS.includes(kind) ? kind : 'info';

    // Drop the oldest notice (and cancel its timer) before appending the new one.
    while (notices.length >= limit) {
      removeNotice(notices[0]);
    }

    const node = document.createElement('p');
    node.className = `toast toast-${normalizedKind}`;
    const label = document.createElement('span');
    label.className = 'toast-text';
    label.textContent = text;
    node.append(label);

    const totalMs = action ? undoMs : toastMs;
    const notice = {
      kind: normalizedKind,
      node,
      controls: [],
      timer: null,
      progress: null,
      remaining: totalMs,
      startedAt: Date.now(),
      depth: 0,
    };

    let actionFired = false;
    const dismiss = () => removeNotice(notice);

    if (action) {
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'toast-action';
      button.textContent = action.label;
      button.addEventListener('click', () => {
        if (actionFired) { return; }
        actionFired = true;
        dismiss();
        action.onClick?.();
      });
      node.append(button);
      notice.controls.push(button);
    }

    const closeBtn = document.createElement('button');
    closeBtn.type = 'button';
    closeBtn.className = 'toast-close';
    closeBtn.setAttribute('aria-label', '通知を閉じる');
    closeBtn.textContent = '×';
    closeBtn.addEventListener('click', dismiss);
    node.append(closeBtn);
    notice.controls.push(closeBtn);

    node.addEventListener('pointerenter', () => pauseTimer(notice));
    node.addEventListener('pointerleave', () => startTimer(notice));
    node.addEventListener('focusin', () => pauseTimer(notice));
    node.addEventListener('focusout', () => startTimer(notice));

    notices.push(notice);
    containerEl.append(node);
    reindex();
    animateToastEnter(node);
    notice.progress = createToastProgressBar(node, totalMs);
    startTimer(notice);
    return notice;
  }

  function clear() {
    for (const notice of [...notices]) {
      cancelTimer(notice);
      detach(containerEl, notice.node);
    }
    notices.length = 0;
  }

  return {
    push,
    clear,
    size: () => notices.length,
  };
}
