// SPDX-License-Identifier: MIT
// affectui-style Progress Tracker: ordered step rows plus a progressbar
// driven by the arm auto-grasp pipeline state.

import { renderNumberFlow } from './motion_kit.js';

export function createProgressSteps({ rootEl, listEl, countEl, barEl, fillEl, steps = [] } = {}) {
  const stepList = Array.isArray(steps) ? steps.filter((step) => step && step.id) : [];
  const total = stepList.length;
  const known = new Set(stepList.map((step) => step.id));
  const rows = new Map();

  if (listEl) {
    listEl.replaceChildren();
    for (const step of stepList) {
      const li = document.createElement('li');
      li.setAttribute('data-step', step.id);
      li.textContent = step.label ?? step.id;
      listEl.append(li);
      rows.set(step.id, li);
    }
  }

  if (barEl) {
    barEl.setAttribute('role', 'progressbar');
    barEl.setAttribute('aria-valuemin', '0');
    barEl.setAttribute('aria-valuemax', String(total));
    barEl.setAttribute('aria-valuenow', '0');
    barEl.setAttribute('aria-valuetext', `0 / ${total} 工程完了`);
  }

  function render({ activeId = null, doneIds = [], complete = false } = {}) {
    const isComplete = complete === true && total > 0;
    const done = new Set();
    if (isComplete) {
      for (const step of stepList) { done.add(step.id); }
    } else if (Array.isArray(doneIds)) {
      for (const id of doneIds) {
        if (known.has(id)) { done.add(id); }
      }
    }

    let active = null;
    if (!isComplete && activeId !== null && activeId !== undefined && known.has(activeId) && !done.has(activeId)) {
      active = activeId;
    }

    for (const step of stepList) {
      const row = rows.get(step.id);
      if (!row) { continue; }
      const isDone = done.has(step.id);
      const isActive = active === step.id;
      if (isDone) { row.setAttribute('data-done', ''); }
      else { row.removeAttribute('data-done'); }
      if (isActive) {
        row.setAttribute('data-active', '');
        row.setAttribute('aria-current', 'step');
      } else {
        row.removeAttribute('data-active');
        row.removeAttribute('aria-current');
      }
      row.classList?.toggle?.('is-done', isDone);
      row.classList?.toggle?.('is-active', isActive);
    }

    const doneCount = done.size;

    if (rootEl) {
      if (isComplete) { rootEl.setAttribute('data-complete', ''); }
      else { rootEl.removeAttribute('data-complete'); }
    }

    if (countEl) {
      const text = `${doneCount}/${total}`;
      if (typeof renderNumberFlow === 'function') { renderNumberFlow(countEl, text); }
      else { countEl.textContent = text; }
    }

    if (barEl) {
      barEl.setAttribute('aria-valuemin', '0');
      barEl.setAttribute('aria-valuemax', String(total));
      barEl.setAttribute('aria-valuenow', String(doneCount));
      barEl.setAttribute('aria-valuetext', `${doneCount} / ${total} 工程完了`);
    }

    if (fillEl && fillEl.style) {
      const scale = total > 0 ? doneCount / total : 0;
      fillEl.style.transform = `scaleX(${scale})`;
    }

    return { activeId: active, doneIds: [...done], doneCount, total, complete: isComplete };
  }

  return { render };
}
