// SPDX-License-Identifier: MIT
// Unified motion primitives for Meister 2026 Web UI.
// Adapts core interaction patterns from bezier-easing, number-flow, motion,
// dnd-kit, magicui, animate-ui, and react-bits to buildless Vanilla ES Modules
// while respecting DESIGN.md (0px radius, zero shadow/blur, prefers-reduced-motion).
'use strict';

import bezier from '../vendor/bezier-easing/bezier-easing.mjs';

export const EASE = {
  swiss: bezier(0.2, 0, 0, 1),
  settle: bezier(0.22, 1, 0.36, 1),
  press: bezier(0.32, 0.72, 0, 1),
  cssSwiss: 'cubic-bezier(0.2, 0, 0, 1)',
  cssSettle: 'cubic-bezier(0.22, 1, 0.36, 1)',
};

export function prefersReducedMotion() {
  return Boolean(
    typeof window !== 'undefined' &&
    window.matchMedia &&
    window.matchMedia('(prefers-reduced-motion: reduce)').matches,
  );
}

function canAnimate(el) {
  return Boolean(el && typeof el.animate === 'function' && !prefersReducedMotion());
}

// ---------- 1. NumberFlow-inspired Rolling Digit Telemetry ----------

export function tokenizeNumberFlow(text) {
  const str = String(text ?? '');
  const tokens = [];
  for (let i = 0; i < str.length; i += 1) {
    const ch = str[i];
    const isDigit = ch >= '0' && ch <= '9';
    tokens.push({ ch, isDigit });
  }
  return tokens;
}

const numberFlowState = new WeakMap();

export function renderNumberFlow(el, nextText) {
  if (!el) return;
  const text = String(nextText ?? '');
  const prev = numberFlowState.get(el);
  if (prev && prev.text === text) return;

  const hasDigit = /\d/.test(text);
  // Keep plain text when non-numeric, reduced-motion, or non-DOM test stubs.
  if (!hasDigit || prefersReducedMotion() || typeof document === 'undefined' || !el.ownerDocument) {
    el.textContent = text;
    numberFlowState.set(el, { text, tokens: null });
    return;
  }

  const tokens = tokenizeNumberFlow(text);
  const prevTokens = prev?.tokens;
  const canDiffInPlace =
    prevTokens &&
    prevTokens.length === tokens.length &&
    el.childNodes.length === tokens.length &&
    tokens.every((t, i) => t.isDigit === prevTokens[i].isDigit);

  if (canDiffInPlace) {
    tokens.forEach((tok, i) => {
      const node = el.childNodes[i];
      if (!tok.isDigit) {
        if (node.textContent !== tok.ch) node.textContent = tok.ch;
        return;
      }
      const prevCh = prevTokens[i].ch;
      if (prevCh === tok.ch) return;
      const track = node.firstElementChild;
      if (!track) return;
      const prevDigit = Number(prevCh);
      const nextDigit = Number(tok.ch);
      const dir = nextDigit > prevDigit ? 1 : -1;
      track.textContent = tok.ch;
      if (canAnimate(track)) {
        track.animate(
          [
            { transform: `translateY(${dir * 65}%)`, opacity: 0.25 },
            { transform: 'translateY(0%)', opacity: 1 },
          ],
          { duration: 190, easing: EASE.cssSettle },
        );
      }
    });
    numberFlowState.set(el, { text, tokens });
    return;
  }

  const frag = el.ownerDocument.createDocumentFragment();
  tokens.forEach((tok) => {
    if (!tok.isDigit) {
      const lit = el.ownerDocument.createElement('span');
      lit.className = 'nf-lit';
      lit.textContent = tok.ch;
      frag.append(lit);
      return;
    }
    const slot = el.ownerDocument.createElement('span');
    slot.className = 'nf-slot';
    const digit = el.ownerDocument.createElement('span');
    digit.className = 'nf-digit';
    digit.textContent = tok.ch;
    slot.append(digit);
    frag.append(slot);
  });
  el.replaceChildren(frag);
  numberFlowState.set(el, { text, tokens });
}

// ---------- 2. Motion + dnd-kit FLIP Layout Engine ----------

export function capturePositions(container, selector) {
  const map = new Map();
  if (!container || prefersReducedMotion()) return map;
  container.querySelectorAll(selector).forEach((el) => {
    const key = el.dataset.flipKey || el.dataset.index || el.id;
    if (!key) return;
    map.set(key, el.getBoundingClientRect());
  });
  return map;
}

export function animateFlip(container, selector, snapshot, { duration = 200 } = {}) {
  if (!container || !snapshot || snapshot.size === 0 || prefersReducedMotion()) return;
  container.querySelectorAll(selector).forEach((el) => {
    const key = el.dataset.flipKey || el.dataset.index || el.id;
    const prev = snapshot.get(key);
    if (!prev || !canAnimate(el)) return;
    const next = el.getBoundingClientRect();
    const dx = prev.left - next.left;
    const dy = prev.top - next.top;
    if (Math.abs(dx) < 0.5 && Math.abs(dy) < 0.5) return;
    el.animate(
      [
        { transform: `translate3d(${dx}px, ${dy}px, 0)` },
        { transform: 'translate3d(0, 0, 0)' },
      ],
      { duration, easing: EASE.cssSettle },
    );
  });
}

// ---------- 3. Shared-Element Sliding Rail Indicator ----------

export function createSlidingIndicator(railGroupEl) {
  if (!railGroupEl || typeof document === 'undefined') {
    return { sync: () => {} };
  }
  const bar = document.createElement('span');
  bar.className = 'rail-indicator';
  bar.setAttribute('aria-hidden', 'true');
  railGroupEl.append(bar);

  let initialized = false;

  function sync(activeBtn, immediate = false) {
    if (!activeBtn) {
      bar.style.opacity = '0';
      return;
    }
    const groupRect = railGroupEl.getBoundingClientRect();
    const btnRect = activeBtn.getBoundingClientRect();
    if (groupRect.width === 0 || btnRect.width === 0) return;

    // Match CSS layout orientation so horizontal mobile bars never get a vertical tick.
    const horizontal = getComputedStyle(railGroupEl).flexDirection === 'row';
    const nextTransform = horizontal
      ? `translate3d(${Math.round(btnRect.left - groupRect.left)}px, 0, 0)`
      : `translate3d(0, ${Math.round(btnRect.top - groupRect.top)}px, 0)`;

    bar.style.opacity = '1';
    if (horizontal) {
      bar.style.width = `${Math.round(btnRect.width)}px`;
      bar.style.height = '2px';
    } else {
      bar.style.width = '3px';
      bar.style.height = `${Math.round(btnRect.height)}px`;
    }

    if (!initialized || immediate || prefersReducedMotion()) {
      bar.style.transition = 'none';
      bar.style.transform = nextTransform;
      initialized = true;
      return;
    }
    bar.style.transition = `transform 160ms ${EASE.cssSwiss}, opacity 160ms ${EASE.cssSwiss}`;
    bar.style.transform = nextTransform;
  }

  return { sync };
}

// ---------- 4. Pane, Toast & Dialog Micro-Transitions ----------

export function animatePaneEnter(paneEl) {
  if (!canAnimate(paneEl)) return;
  paneEl.animate(
    [
      { opacity: 0.4, transform: 'translateY(5px)' },
      { opacity: 1, transform: 'translateY(0)' },
    ],
    { duration: 150, easing: EASE.cssSwiss },
  );
}

export function animateDialogEnter(dialogEl) {
  if (!canAnimate(dialogEl)) return;
  dialogEl.animate(
    [
      { opacity: 0, transform: 'translateY(-6px)' },
      { opacity: 1, transform: 'translateY(0)' },
    ],
    { duration: 150, easing: EASE.cssSettle },
  );
}

export function animateToastEnter(node) {
  if (!canAnimate(node)) return;
  node.animate(
    [
      { opacity: 0, transform: 'translateY(8px)' },
      { opacity: 1, transform: 'translateY(0)' },
    ],
    { duration: 170, easing: EASE.cssSettle },
  );
}

// Magic UI-inspired countdown bar synced with hover-pause timer.
export function createToastProgressBar(node, totalMs) {
  if (!node || typeof document === 'undefined') {
    return { pause: () => {}, resume: () => {} };
  }
  const track = document.createElement('span');
  track.className = 'toast-progress';
  track.setAttribute('aria-hidden', 'true');
  node.append(track);

  let anim = null;
  if (canAnimate(track)) {
    anim = track.animate(
      [{ transform: 'scaleX(1)' }, { transform: 'scaleX(0)' }],
      { duration: totalMs, easing: 'linear', fill: 'forwards' },
    );
  }
  return {
    pause: () => {
      try { anim?.pause(); } catch {}
    },
    resume: () => {
      try { anim?.play(); } catch {}
    },
  };
}

// ---------- 5. Magic UI / Animate UI Copy Feedback ----------

export function attachCopyFeedback(btn, getText, { resetMs = 1400 } = {}) {
  if (!btn) return;
  let timer = null;
  const labelEl = btn.querySelector('[data-copy-label]');
  const defaultLabel = labelEl ? labelEl.textContent : btn.textContent;

  btn.addEventListener('click', async () => {
    const text = String(getText?.() ?? '').trim();
    if (!text) return;
    let copied = false;
    try {
      if (navigator.clipboard?.writeText) {
        await navigator.clipboard.writeText(text);
        copied = true;
      }
    } catch {
      copied = false;
    }
    if (!copied) return;
    btn.classList.add('is-copied');
    if (labelEl) labelEl.textContent = 'コピー済';
    else btn.textContent = 'コピー済';
    if (timer !== null) clearTimeout(timer);
    timer = setTimeout(() => {
      btn.classList.remove('is-copied');
      if (labelEl) labelEl.textContent = defaultLabel;
      else btn.textContent = defaultLabel;
      timer = null;
    }, resetMs);
  });
}

// ---------- 6. React Bits-inspired Subtle Staggered Title Reveal ----------

export function revealTitleLetters(el) {
  if (!el || prefersReducedMotion() || typeof document === 'undefined') return;
  const raw = el.textContent || '';
  if (!raw.trim() || el.dataset.revealed === '1') return;
  el.dataset.revealed = '1';
  el.setAttribute('aria-label', raw);
  const frag = document.createDocumentFragment();
  [...raw].forEach((ch, idx) => {
    const span = document.createElement('span');
    span.className = 'rb-char';
    span.setAttribute('aria-hidden', 'true');
    span.textContent = ch === ' ' ? '\u00A0' : ch;
    if (canAnimate(span)) {
      span.animate(
        [
          { opacity: 0, transform: 'translateY(3px)' },
          { opacity: 1, transform: 'translateY(0)' },
        ],
        { duration: 220, delay: idx * 18, easing: EASE.cssSettle, fill: 'both' },
      );
    }
    frag.append(span);
  });
  el.replaceChildren(frag);
}
