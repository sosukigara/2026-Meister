// SPDX-License-Identifier: MIT
'use strict';

import { animateDialogEnter } from './motion_kit.js';

export function createCommandPalette({ getActions }) {
  let dialog = null;
  let input = null;
  let list = null;
  let filtered = [];
  let activeIndex = 0;

  function ensureDom() {
    if (dialog) return;
    dialog = document.createElement('dialog');
    dialog.id = 'cmd-palette';
    dialog.className = 'cmd-palette';
    dialog.setAttribute('aria-label', 'コマンドパレット');

    const head = document.createElement('div');
    head.className = 'cmd-palette-head';
    input = document.createElement('input');
    input.type = 'search';
    input.className = 'cmd-palette-input';
    input.placeholder = 'コマンド・タブ・操作を検索…';
    input.autocomplete = 'off';
    input.setAttribute('aria-label', 'コマンドを検索');
    input.setAttribute('role', 'combobox');
    input.setAttribute('aria-autocomplete', 'list');
    input.setAttribute('aria-expanded', 'true');
    input.setAttribute('aria-controls', 'cmd-palette-list');
    const esc = document.createElement('kbd');
    esc.textContent = 'Esc';
    head.append(input, esc);

    list = document.createElement('ul');
    list.id = 'cmd-palette-list';
    list.className = 'cmd-palette-list';
    list.setAttribute('role', 'listbox');

    dialog.append(head, list);
    document.body.append(dialog);

    input.addEventListener('input', () => {
      activeIndex = 0;
      render();
    });
    input.addEventListener('keydown', onKeyDown);
    dialog.addEventListener('click', (event) => {
      if (event.target === dialog) close();
    });
    dialog.addEventListener('close', () => {
      input.value = '';
    });
  }

  function render() {
    const query = input.value.trim().toLowerCase();
    const actions = getActions();
    filtered = query
      ? actions.filter((a) => `${a.label} ${a.group || ''} ${a.keywords || ''}`.toLowerCase().includes(query))
      : actions;
    if (activeIndex >= filtered.length) activeIndex = Math.max(0, filtered.length - 1);

    list.replaceChildren();
    if (filtered.length === 0) {
      input.removeAttribute('aria-activedescendant');
      const empty = document.createElement('li');
      empty.className = 'cmd-palette-empty';
      empty.textContent = '一致するコマンドがありません';
      list.append(empty);
      return;
    }

    filtered.forEach((action, index) => {
      const li = document.createElement('li');
      li.id = `cmd-palette-opt-${index}`;
      li.className = 'cmd-palette-item';
      li.setAttribute('role', 'option');
      li.setAttribute('aria-selected', String(index === activeIndex));
      li.classList.toggle('is-active', index === activeIndex);

      const left = document.createElement('span');
      left.className = 'cmd-palette-label';
      left.textContent = action.label;

      const right = document.createElement('span');
      right.className = 'cmd-palette-meta';
      if (action.group) {
        const grp = document.createElement('span');
        grp.className = 'cmd-palette-group';
        grp.textContent = action.group;
        right.append(grp);
      }
      if (action.shortcut) {
        const kbd = document.createElement('kbd');
        kbd.textContent = action.shortcut;
        right.append(kbd);
      }

      li.append(left, right);
      li.addEventListener('pointerenter', () => {
        activeIndex = index;
        updateActive();
      });
      li.addEventListener('click', () => {
        close();
        action.run();
      });
      list.append(li);
    });
    input.setAttribute('aria-activedescendant', `cmd-palette-opt-${activeIndex}`);
  }

  function updateActive() {
    [...list.querySelectorAll('.cmd-palette-item')].forEach((node, idx) => {
      const isAct = idx === activeIndex;
      node.classList.toggle('is-active', isAct);
      node.setAttribute('aria-selected', String(isAct));
      if (isAct) {
        if (node.id) input.setAttribute('aria-activedescendant', node.id);
        node.scrollIntoView({ block: 'nearest' });
      }
    });
  }

  function onKeyDown(event) {
    if (event.isComposing || event.keyCode === 229) return;
    if (event.key === 'ArrowDown') {
      event.preventDefault();
      if (filtered.length > 0) {
        activeIndex = (activeIndex + 1) % filtered.length;
        updateActive();
      }
    } else if (event.key === 'ArrowUp') {
      event.preventDefault();
      if (filtered.length > 0) {
        activeIndex = (activeIndex - 1 + filtered.length) % filtered.length;
        updateActive();
      }
    } else if (event.key === 'Enter') {
      event.preventDefault();
      const target = filtered[activeIndex];
      if (target) {
        close();
        target.run();
      }
    } else if (event.key === 'Escape') {
      event.preventDefault();
      close();
    }
  }

  function open() {
    ensureDom();
    activeIndex = 0;
    input.value = '';
    render();
    if (!dialog.open) {
      dialog.showModal();
      animateDialogEnter(dialog);
    }
    requestAnimationFrame(() => input.focus());
  }

  function close() {
    if (dialog?.open) dialog.close();
  }

  function toggle() {
    if (dialog?.open) close();
    else open();
  }

  window.addEventListener('keydown', (event) => {
    if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 'k') {
      event.preventDefault();
      toggle();
    }
  });

  return { open, close, toggle };
}
