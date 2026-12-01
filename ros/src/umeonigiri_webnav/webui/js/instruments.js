// SPDX-License-Identifier: MIT
'use strict';

function gauge(root, name) {
  const element = root.getElementById(`gauge-${name}`);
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
    vision: gauge(root, 'vision'),
    nav: gauge(root, 'nav'),
    arm: gauge(root, 'arm'),
  };

  function set(name, { value, note, tone = 'idle' }) {
    const target = gauges[name];
    target.value.textContent = value;
    target.note.textContent = note;
    target.element.dataset.tone = tone;
  }

  return {
    set,
    setMap: (state) => set('map', state),
    setPose: (state) => set('pose', state),
    setVision: (state) => set('vision', state),
    setNav: (state) => set('nav', state),
    setArm: (state) => set('arm', state),
  };
}
