// SPDX-License-Identifier: MIT
// affectui-style Thinking Loader: a small working pill with elapsed time for
// NLU command execution. CSS drives the spinner / check glyph via data-state.

export function formatElapsed(seconds) {
  const total = Math.max(0, Math.round(Number(seconds) || 0));
  if (total < 60) { return `${total}s`; }
  if (total < 3600) {
    const minutes = Math.floor(total / 60);
    const secs = total % 60;
    return `${minutes}m ${String(secs).padStart(2, '0')}s`;
  }
  const hours = Math.floor(total / 3600);
  const minutes = Math.floor((total % 3600) / 60);
  return `${hours}h ${String(minutes).padStart(2, '0')}m`;
}

export function createWorkingPill({ rootEl, labelEl, now = () => Date.now() } = {}) {
  let state = 'idle';
  let startedAt = null;

  if (rootEl) {
    rootEl.setAttribute('role', 'status');
    rootEl.setAttribute('aria-live', 'polite');
    if (rootEl.dataset) { rootEl.dataset.state = 'idle'; }
    rootEl.hidden = true;
  }

  function syncState(next) {
    state = next;
    if (!rootEl) { return; }
    if (rootEl.dataset) { rootEl.dataset.state = next; }
    rootEl.hidden = next === 'idle';
  }

  function setLabel(text) {
    if (labelEl) { labelEl.textContent = text; }
  }

  function setPhase(label) {
    if (state !== 'active') { return; }
    if (label) { setLabel(label); }
  }

  function start(label) {
    if (state === 'active') {
      setPhase(label);
      return;
    }
    startedAt = now();
    syncState('active');
    setLabel(label || '実行中');
  }

  function finish(label) {
    if (state !== 'active') { return; }
    const elapsed = Math.max(1, Math.round((now() - startedAt) / 1000));
    syncState('done');
    setLabel(`${label || '完了'} (${formatElapsed(elapsed)})`);
  }

  function reset() {
    startedAt = null;
    syncState('idle');
    setLabel('');
  }

  return {
    start,
    setPhase,
    finish,
    reset,
    isActive: () => state === 'active',
    elapsedMs: () => (startedAt === null ? 0 : Math.max(0, now() - startedAt)),
  };
}
