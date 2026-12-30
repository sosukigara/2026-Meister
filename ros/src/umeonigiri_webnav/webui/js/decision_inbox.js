// SPDX-License-Identifier: MIT
// affectui-style Decision Inbox: ambiguous NLU candidates rendered as rows with
// two real buttons. Each decision fires `onDecide` exactly once, shows a status
// confirmation, then removes itself after `confirmMs`.

export function createDecisionInbox({
  containerEl,
  onDecide,
  confirmMs = 1100,
  scheduler = setTimeout,
  cancelScheduler = clearTimeout,
} = {}) {
  const entries = [];
  let generation = 0;
  let headerEl = null;
  let listEl = null;

  function openEntries() {
    return entries.filter((entry) => !entry.removed);
  }

  function updateHeader() {
    if (!headerEl) { return; }
    const open = openEntries().length;
    headerEl.textContent = open > 0 ? `${open} 件の確認待ち` : '確認待ちはありません';
  }

  function ensureDom() {
    if (!containerEl || (headerEl && listEl)) { return; }
    headerEl = document.createElement('div');
    headerEl.className = 'decision-inbox-head';
    headerEl.setAttribute('aria-live', 'polite');
    listEl = document.createElement('div');
    listEl.className = 'decision-inbox-list';
    containerEl.replaceChildren(headerEl, listEl);
    updateHeader();
  }

  function cancelEntryTimer(entry) {
    if (entry.timerId === null || entry.timerId === undefined) { return; }
    try {
      cancelScheduler(entry.timerId);
    } catch {
      // Timer may already have fired.
    }
    entry.timerId = null;
  }

  function detachRow(entry) {
    if (!entry.rowEl) { return; }
    if (typeof entry.rowEl.remove === 'function') { entry.rowEl.remove(); }
    else { listEl?.removeChild?.(entry.rowEl); }
  }

  function removeEntry(entry, expectedGeneration) {
    if (expectedGeneration !== generation) { return; }
    cancelEntryTimer(entry);
    if (entry.removed) { return; }
    entry.removed = true;
    detachRow(entry);
    updateHeader();
  }

  function decide(entry, choice) {
    if (entry.decided) { return; }
    entry.decided = true;
    const expected = generation;
    const decision = entry.decision;
    const label = choice === 'primary' ? decision.primary : decision.secondary;
    for (const btn of entry.buttons) { btn.disabled = true; }

    try {
      onDecide?.(decision, choice);
    } catch {
      // Consumer failures must not break inbox state transitions.
    }
    if (entry.removed) { return; }

    const status = document.createElement('p');
    status.className = 'decision-confirm';
    status.setAttribute('role', 'status');
    status.textContent = `「${label ?? ''}」を選択しました`;
    entry.actionsEl?.replaceChildren(status);

    entry.timerId = scheduler(() => {
      entry.timerId = null;
      removeEntry(entry, expected);
    }, confirmMs);
  }

  function clear() {
    generation += 1;
    for (const entry of entries) {
      cancelEntryTimer(entry);
      entry.removed = true;
      detachRow(entry);
    }
    entries.length = 0;
    listEl?.replaceChildren();
    updateHeader();
    if (containerEl) { containerEl.hidden = true; }
  }

  function show(decisions) {
    ensureDom();
    if (!containerEl) { return; }

    generation += 1;
    for (const entry of entries) { cancelEntryTimer(entry); }
    entries.length = 0;
    listEl?.replaceChildren();

    if (!Array.isArray(decisions) || decisions.length === 0) {
      updateHeader();
      containerEl.hidden = true;
      return;
    }

    containerEl.hidden = false;

    decisions.forEach((decision, index) => {
      if (!decision || typeof decision !== 'object') { return; }

      const rowEl = document.createElement('div');
      rowEl.className = 'decision-row';
      rowEl.dataset.decisionId = String(decision.id ?? index);

      const titleEl = document.createElement('p');
      titleEl.className = 'decision-title';
      titleEl.textContent = decision.title ?? '';
      rowEl.append(titleEl);

      if (decision.detail) {
        const detailEl = document.createElement('p');
        detailEl.className = 'decision-detail';
        detailEl.textContent = decision.detail;
        rowEl.append(detailEl);
      }

      const actionsEl = document.createElement('div');
      actionsEl.className = 'decision-actions';

      const entry = {
        decision,
        rowEl,
        actionsEl,
        buttons: [],
        decided: false,
        removed: false,
        timerId: null,
      };

      const primaryBtn = document.createElement('button');
      primaryBtn.type = 'button';
      primaryBtn.className = 'btn btn-primary btn-sm decision-choice';
      primaryBtn.textContent = decision.primary ?? '';
      primaryBtn.addEventListener('click', () => decide(entry, 'primary'));

      const secondaryBtn = document.createElement('button');
      secondaryBtn.type = 'button';
      secondaryBtn.className = 'btn btn-ghost btn-sm decision-choice';
      secondaryBtn.textContent = decision.secondary ?? '';
      secondaryBtn.addEventListener('click', () => decide(entry, 'secondary'));

      entry.buttons.push(primaryBtn, secondaryBtn);
      actionsEl.append(primaryBtn, secondaryBtn);
      rowEl.append(actionsEl);
      listEl.append(rowEl);
      entries.push(entry);
    });

    updateHeader();
  }

  ensureDom();
  if (containerEl) { containerEl.hidden = true; }

  return {
    show,
    clear,
    openCount: () => openEntries().length,
  };
}
