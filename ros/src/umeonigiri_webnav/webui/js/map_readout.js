// SPDX-License-Identifier: MIT
// Coalesce pointermove updates to one DOM write per animation frame.
'use strict';

import { degrees, meters } from './format.js';

export function createMapReadout(readoutEl, zoomEl) {
  let info = null;
  let frame = 0;

  function paint() {
    frame = 0;
    if (!info) {
      readoutEl.textContent = '—';
      readoutEl.classList.remove('is-active');
      return;
    }
    if (info.outside) {
      readoutEl.textContent = '地図外';
      readoutEl.classList.remove('is-active');
      return;
    }
    if (Number.isFinite(info.yaw)) {
      readoutEl.textContent = `向き ${degrees(info.yaw)}`;
      readoutEl.classList.add('is-active');
      return;
    }
    const dist = Number.isFinite(info.robotDistance)
      ? ` · 機体から ${meters(info.robotDistance, 2)} m`
      : '';
    readoutEl.textContent = `x ${meters(info.x, 2)} / y ${meters(info.y, 2)} m${dist}`;
    readoutEl.classList.remove('is-active');
  }

  return {
    update(next) {
      info = next;
      if (frame !== 0) return;
      frame = requestAnimationFrame(paint);
    },
    setZoom(percent) {
      if (!zoomEl || !Number.isFinite(percent)) return;
      zoomEl.textContent = `${Math.round(percent)}%`;
    },
  };
}
