// SPDX-License-Identifier: MIT
'use strict';

import { renderNumberFlow } from './motion_kit.js';

function gauge(root, name) {
  const element = root.getElementById(`gauge-${name}`);
  if (!element) return null;
  return {
    element,
    value: element.querySelector('[data-value]'),
    note: element.querySelector('[data-note]'),
  };
}

export function createSignalStrip(root = document) {
  const gauges = {
    map: gauge(root, 'map'),
    pose: gauge(root, 'pose'),
    velocity: gauge(root, 'velocity'),
    vision: gauge(root, 'vision'),
    nav: gauge(root, 'nav'),
    arm: gauge(root, 'arm'),
  };

  function set(name, { value, note, tone = 'idle' }) {
    const target = gauges[name];
    if (!target) return;
    const valStr = value == null ? '' : String(value).trim();
    const noteStr = note == null ? '' : String(note).trim();
    const isEmptyVal = !valStr || valStr === '—';
    const isEmptyNote = !noteStr || noteStr === '—';

    if (target.value) {
      renderNumberFlow(target.value, value);
      target.value.hidden = isEmptyVal && !isEmptyNote;
    }
    if (target.note) {
      target.note.textContent = note;
      target.note.hidden = isEmptyNote || (!isEmptyVal && noteStr === valStr);
    }
    target.element.dataset.tone = tone;
  }

  return {
    set,
    setMap: (state) => set('map', state),
    setPose: (state) => set('pose', state),
    setVelocity: (state) => set('velocity', state),
    setVision: (state) => set('vision', state),
    setNav: (state) => set('nav', state),
    setArm: (state) => set('arm', state),
  };
}
