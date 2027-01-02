// SPDX-License-Identifier: MIT
// affectui-style Tool Call Card: expandable command-history row with parsed JSON
// detail, optional retry (failed entries only), and clipboard copy.

function formatCardDuration(ms) {
  if (!Number.isFinite(ms) || ms < 0) { return ''; }
  if (ms < 1000) { return `${Math.round(ms)}ms`; }
  return `${(Math.round(ms / 100) / 10).toFixed(1)}s`;
}

export function createCommandCard({
  item,
  idPrefix = 'cmd-card',
  openOnError = false,
  onRetry,
  onCopy,
} = {}) {
  const data = item || {};
  const startOpen = Boolean(openOnError && data.tone === 'bad');
  const li = document.createElement('li');
  li.className = 'cmd-card cmd-history-item';
  li.dataset.tone = data.tone || 'idle';
  li.dataset.open = String(startOpen);

  const detailId = `${idPrefix}-detail`;

  const head = document.createElement('button');
  head.type = 'button';
  head.className = 'cmd-card-head';
  head.setAttribute('aria-expanded', String(startOpen));
  head.setAttribute('aria-controls', detailId);

  const meta = document.createElement('span');
  meta.className = 'cmd-history-meta';
  const time = document.createElement('time');
  time.textContent = data.time ?? '';
  const tier = document.createElement('span');
  tier.className = 'cmd-history-tier';
  tier.textContent = data.tier ?? '';
  const status = document.createElement('span');
  status.className = 'cmd-history-status';
  status.textContent = data.statusText ?? '';
  meta.append(time, tier, status);
  const durText = formatCardDuration(data.durationMs);
  if (durText) {
    const dur = document.createElement('span');
    dur.className = 'cmd-card-duration';
    dur.textContent = durText;
    meta.append(dur);
  }
  const chevron = document.createElement('span');
  chevron.className = 'cmd-card-chevron';
  chevron.setAttribute('aria-hidden', 'true');
  chevron.textContent = '›';
  meta.append(chevron);

  const main = document.createElement('span');
  main.className = 'cmd-history-text';
  main.textContent = `「${data.text ?? ''}」 → ${data.summary ?? ''}`;

  head.append(meta, main);

  const detail = document.createElement('div');
  detail.className = 'cmd-card-detail';
  detail.id = detailId;
  detail.hidden = !startOpen;

  const json = JSON.stringify(data.parsed ?? {}, null, 2);
  const pre = document.createElement('pre');
  pre.className = 'cmd-card-json';
  pre.textContent = json;
  detail.append(pre);

  const actions = document.createElement('div');
  actions.className = 'cmd-card-actions';

  if (data.tone === 'bad' && data.parsed && typeof onRetry === 'function') {
    let retried = false;
    const retryBtn = document.createElement('button');
    retryBtn.type = 'button';
    retryBtn.className = 'btn btn-tonal btn-xs cmd-card-retry';
    retryBtn.textContent = '再実行';
    retryBtn.addEventListener('click', () => {
      if (retried) { return; }
      retried = true;
      onRetry(data);
    });
    actions.append(retryBtn);
  }

  const clipboard = (() => {
    try {
      if (typeof navigator === 'undefined' || !navigator.clipboard) { return null; }
      return typeof navigator.clipboard.writeText === 'function' ? navigator.clipboard : null;
    } catch {
      return null;
    }
  })();

  if (typeof onCopy === 'function' || clipboard) {
    const copyBtn = document.createElement('button');
    copyBtn.type = 'button';
    copyBtn.className = 'btn btn-ghost btn-xs cmd-card-copy';
    copyBtn.textContent = 'JSON コピー';
    let resetTimer = null;

    const showFeedback = (ok) => {
      copyBtn.textContent = ok ? 'コピー済' : 'コピー失敗';
      if (resetTimer !== null) { clearTimeout(resetTimer); }
      resetTimer = setTimeout(() => {
        copyBtn.textContent = 'JSON コピー';
        resetTimer = null;
      }, 1400);
    };

    copyBtn.addEventListener('click', () => {
      try {
        if (typeof onCopy === 'function') {
          const result = onCopy(json);
          if (result && typeof result.then === 'function') {
            result.then(() => showFeedback(true), () => showFeedback(false));
          } else {
            showFeedback(true);
          }
          return;
        }
        const result = clipboard.writeText(json);
        if (result && typeof result.then === 'function') {
          result.then(() => showFeedback(true), () => showFeedback(false));
        } else {
          showFeedback(true);
        }
      } catch {
        showFeedback(false);
      }
    });
    actions.append(copyBtn);
  }

  if (actions.children && actions.children.length > 0) { detail.append(actions); }

  head.addEventListener('click', () => {
    const expanded = head.getAttribute('aria-expanded') === 'true';
    const next = !expanded;
    head.setAttribute('aria-expanded', String(next));
    li.dataset.open = String(next);
    detail.hidden = !next;
  });

  li.append(head, detail);
  return li;
}
