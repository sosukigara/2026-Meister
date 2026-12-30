// SPDX-License-Identifier: MIT
// affectui-style Empty State: shared accessible presentation for runtime-rendered
// empty lists (icon tile, title, optional text, optional action).

const SVG_NS = 'http://www.w3.org/2000/svg';

const ICON_PATHS = {
  default: 'M5 12h14M12 5v14',
  log: 'M5 7h14M5 12h14M5 17h9',
  cmd: 'M5 7l4 5-4 5M12 17h7',
  map: 'M4 6l5-2 6 2 5-2v14l-5 2-6-2-5 2z',
  vision: 'M2 12s3.5-6 10-6 10 6 10 6-3.5 6-10 6-10-6-10-6zM12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6z',
  param: 'M4 7h16M4 12h16M4 17h16',
};

function buildIconTile(icon) {
  const tile = document.createElement('span');
  tile.className = 'empty-state-icon';
  tile.setAttribute('aria-hidden', 'true');
  const key = Object.hasOwn(ICON_PATHS, icon) ? icon : 'default';
  if (typeof document.createElementNS === 'function') {
    const svg = document.createElementNS(SVG_NS, 'svg');
    svg.setAttribute('viewBox', '0 0 24 24');
    svg.setAttribute('width', '20');
    svg.setAttribute('height', '20');
    svg.setAttribute('fill', 'none');
    svg.setAttribute('stroke', 'currentColor');
    svg.setAttribute('stroke-width', '1.5');
    svg.setAttribute('stroke-linecap', 'round');
    svg.setAttribute('stroke-linejoin', 'round');
    svg.setAttribute('aria-hidden', 'true');
    svg.setAttribute('focusable', 'false');
    const path = document.createElementNS(SVG_NS, 'path');
    path.setAttribute('d', ICON_PATHS[key]);
    svg.append(path);
    tile.append(svg);
  }
  return tile;
}

export function createEmptyState({
  title,
  text,
  icon = 'default',
  action = null,
  bare = false,
  tall = false,
} = {}) {
  const root = document.createElement('div');
  root.className = 'empty-state';
  if (bare) { root.setAttribute('data-bare', ''); }
  if (tall) { root.setAttribute('data-tall', ''); }

  if (icon !== null) { root.append(buildIconTile(icon)); }

  const titleEl = document.createElement('p');
  titleEl.className = 'empty-state-title';
  titleEl.textContent = title ?? '';
  root.append(titleEl);

  if (text) {
    const textEl = document.createElement('p');
    textEl.className = 'empty-state-text';
    textEl.textContent = text;
    root.append(textEl);
  }

  if (action) {
    const actionEl = document.createElement('div');
    actionEl.className = 'empty-state-action';
    actionEl.append(action);
    root.append(actionEl);
  }

  return root;
}
