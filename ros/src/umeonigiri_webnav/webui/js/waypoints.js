// SPDX-License-Identifier: MIT
'use strict';

import { degrees, meters, position } from './format.js';
import { animateFlip, capturePositions, renderNumberFlow } from './motion_kit.js';

const STORAGE_KEY = 'meister.waypoints.v1';

export function createWaypointPanel({
  listEl,
  emptyEl,
  countEl,
  distanceEl,
  onHover,
  onCountChange,
  onNotice,
  defaults,
  isInside,
  dialogEl,
  formEl,
  titleEl,
  xEl,
  yEl,
  yawEl,
  stopEl,
  errorEl,
  submitEl,
  cancelEl,
  closeEl,
  prevEl,
  nextEl,
  reorderEl,
}) {
  let waypoints = [];
  let locked = false;
  let active = null;
  let completedCount = 0;
  let nextResume = null;
  let editing = null;
  let dragFromIndex = null;
  let nextFlipId = 1;
  const flipIds = new WeakMap();
  const flipKeyFor = (point) => {
    let id = flipIds.get(point);
    if (!id) {
      id = `wp-${nextFlipId++}`;
      flipIds.set(point, id);
    }
    return id;
  };

  function moveWaypoint(fromIndex, toIndex) {
    if (locked || fromIndex === toIndex) return;
    if (fromIndex < 0 || fromIndex >= waypoints.length) return;
    if (toIndex < 0 || toIndex >= waypoints.length) return;
    const snapshot = capturePositions(listEl, '.waypoint');
    const [moved] = waypoints.splice(fromIndex, 1);
    waypoints.splice(toIndex, 0, moved);
    update({ reason: 'reorder', from: fromIndex, to: toIndex });
    animateFlip(listEl, '.waypoint', snapshot, { duration: 200 });
  }

  function persist() {
    try {
      if (waypoints.length === 0) {
        window.localStorage?.removeItem(STORAGE_KEY);
      } else {
        window.localStorage?.setItem(STORAGE_KEY, JSON.stringify(waypoints));
      }
    } catch {
    }
  }

  function restore() {
    try {
      const raw = window.localStorage?.getItem(STORAGE_KEY);
      if (!raw) return;
      const parsed = JSON.parse(raw);
      if (!Array.isArray(parsed)) return;
      waypoints = parsed
        .filter((p) => p && Number.isFinite(p.x) && Number.isFinite(p.y))
        .map((p) => ({
          x: Number(p.x),
          y: Number(p.y),
          yaw: Number.isFinite(p.yaw) ? Number(p.yaw) : 0,
          stop: p.stop !== false,
        }));
    } catch {
    }
  }

  function legDistance(index) {
    if (index === 0) return null;
    const previous = waypoints[index - 1];
    const current = waypoints[index];
    return Math.hypot(current.x - previous.x, current.y - previous.y);
  }

  function totalDistance() {
    let sum = 0;
    for (let index = 1; index < waypoints.length; index += 1) {
      sum += legDistance(index);
    }
    return sum;
  }

  function applyRowStates() {
    [...listEl.children].forEach((item, i) => {
      const isActive = i === active;
      const isDone = (active !== null && i < active) || i < completedCount;
      const isNext = active === null && nextResume !== null && i === nextResume;
      item.classList.toggle('is-active', isActive);
      item.classList.toggle('is-done', !isActive && isDone);
      item.classList.toggle('is-next', isNext);
      if (isActive) item.setAttribute('aria-current', 'step');
      else item.removeAttribute('aria-current');
      const order = item.querySelector('.waypoint-order');
      if (order) {
        order.textContent = (!isActive && isDone) ? '✓' : String(i + 1);
      }
    });
  }

  function render() {
    if (active !== null && active >= waypoints.length) active = null;
    if (completedCount > waypoints.length) completedCount = 0;
    if (nextResume !== null && nextResume >= waypoints.length) nextResume = null;
    onHover?.(null);
    listEl.replaceChildren();
    waypoints.forEach((point, index) => {
      const item = document.createElement('li');
      item.className = 'waypoint';
      const isActive = index === active;
      const isDone = (active !== null && index < active) || index < completedCount;
      const isNext = active === null && nextResume !== null && index === nextResume;
      if (isActive) {
        item.classList.add('is-active');
        item.setAttribute('aria-current', 'step');
      } else if (isDone) {
        item.classList.add('is-done');
      }
      if (isNext) {
        item.classList.add('is-next');
      }

      const order = document.createElement('span');
      order.className = 'waypoint-order';
      order.textContent = (!isActive && isDone) ? '✓' : String(index + 1);

      const body = document.createElement('button');
      body.type = 'button';
      body.className = 'waypoint-body';
      body.title = locked ? '航行中は編集できません' : `${index + 1} 番目の目的地を編集`;
      body.setAttribute(
        'aria-label',
        `${index + 1} 番目の目的地を編集。${position(point.x, point.y)} m、向き ${degrees(point.yaw)}`,
      );
      body.disabled = locked;
      body.addEventListener('click', () => openEdit(index));
      const coords = document.createElement('span');
      coords.className = 'waypoint-coords';
      coords.textContent = `${position(point.x, point.y)} m`;
      const heading = document.createElement('span');
      heading.className = 'waypoint-heading';
      const distance = legDistance(index);
      const leg = distance === null ? '起点' : `${meters(distance)} m`;
      heading.textContent = `向き ${degrees(point.yaw)} · ${leg}`;
      body.append(coords, heading);

      const isStop = point.stop !== false;
      const modeBtn = document.createElement('button');
      modeBtn.type = 'button';
      modeBtn.className = isStop ? 'waypoint-mode' : 'waypoint-mode is-pass';
      modeBtn.textContent = isStop ? '停止' : '通過';
      modeBtn.title = locked
        ? '航行中は変更できません'
        : isStop
          ? 'クリックで通過に切替'
          : 'クリックで停止に切替';
      modeBtn.setAttribute('aria-pressed', String(!isStop));
      modeBtn.setAttribute(
        'aria-label',
        (index + 1) + ' 番目の目的地: ' + (isStop ? '停止' : '通過') + '（クリックで切替）',
      );
      modeBtn.disabled = locked;
      modeBtn.addEventListener('click', () => {
        if (locked) return;
        waypoints[index] = { ...waypoints[index], stop: !isStop };
        update();
      });

      const remove = document.createElement('button');
      remove.type = 'button';
      remove.className = 'waypoint-remove';
      remove.innerHTML =
        '<svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true">' +
        '<path d="M4 4 12 12M12 4 4 12" fill="none" stroke="currentColor" ' +
        'stroke-width="1.5" stroke-linecap="round"/></svg>';
      remove.title = locked ? '航行中は編集できません' : `${index + 1} 番目を削除`;
      remove.setAttribute('aria-label', `${index + 1} 番目の目的地を削除`);
      remove.disabled = locked;
      remove.addEventListener('click', () => {
        if (locked) return;
        waypoints.splice(index, 1);
        update({ reason: 'delete', index });
      });

      item.addEventListener('pointerenter', () => onHover(index));
      item.addEventListener('pointerleave', () => onHover(null));
      item.addEventListener('focusin', () => onHover(index));
      item.addEventListener('focusout', () => onHover(null));

      // Drag-and-drop + Alt+Arrow reordering (dnd-kit UX, zero dependency)
      item.draggable = !locked;
      item.dataset.index = String(index);
      item.dataset.flipKey = flipKeyFor(point);
      item.addEventListener('dragstart', (event) => {
        if (locked) {
          event.preventDefault();
          return;
        }
        dragFromIndex = index;
        item.classList.add('is-dragging');
        if (event.dataTransfer) {
          event.dataTransfer.effectAllowed = 'move';
          event.dataTransfer.setData('text/plain', String(index));
        }
      });
      item.addEventListener('dragend', () => {
        dragFromIndex = null;
        item.classList.remove('is-dragging');
        listEl.querySelectorAll('.is-drag-over').forEach((n) => n.classList.remove('is-drag-over'));
      });
      item.addEventListener('dragover', (event) => {
        if (locked || dragFromIndex === null || dragFromIndex === index) return;
        event.preventDefault();
        if (event.dataTransfer) event.dataTransfer.dropEffect = 'move';
        item.classList.add('is-drag-over');
      });
      item.addEventListener('dragleave', () => {
        item.classList.remove('is-drag-over');
      });
      item.addEventListener('drop', (event) => {
        if (locked || dragFromIndex === null) return;
        event.preventDefault();
        item.classList.remove('is-drag-over');
        const from = dragFromIndex;
        dragFromIndex = null;
        moveWaypoint(from, index);
      });
      body.addEventListener('keydown', (event) => {
        if (locked || !event.altKey) return;
        if (event.key === 'ArrowUp') {
          event.preventDefault();
          moveWaypoint(index, index - 1);
        } else if (event.key === 'ArrowDown') {
          event.preventDefault();
          moveWaypoint(index, index + 1);
        }
      });

      item.append(order, body, modeBtn, remove);
      listEl.append(item);
    });

    emptyEl.hidden = waypoints.length > 0;
    renderNumberFlow(countEl, String(waypoints.length));
    countEl.hidden = waypoints.length === 0;
    renderNumberFlow(distanceEl, meters(totalDistance()));
  }

  function update(change = { reason: 'update' }) {
    persist();
    render();
    onCountChange(change);
  }

  function scrollToEnd() {
    requestAnimationFrame(() => {
      if (listEl.scrollWidth > listEl.clientWidth) {
        listEl.scrollLeft = listEl.scrollWidth;
      }
      if (listEl.scrollHeight > listEl.clientHeight) {
        listEl.scrollTop = listEl.scrollHeight;
      }
    });
  }

  function addPoint(point) {
    if (locked) return;
    waypoints.push({ x: point.x, y: point.y, yaw: point.yaw, stop: point.stop !== false });
    update();
    scrollToEnd();
  }

  function readNumber(input) {
    const raw = input.value.trim();
    if (raw === '') return NaN;
    return Number(raw);
  }

  function clearError() {
    errorEl.hidden = true;
    errorEl.textContent = '';
    [xEl, yEl, yawEl].forEach((input) => input.removeAttribute('aria-invalid'));
  }

  function showError(message) {
    errorEl.textContent = message;
    errorEl.hidden = false;
    [xEl, yEl, yawEl].forEach((input) => input.setAttribute('aria-invalid', 'true'));
  }

  function fillPoint(point) {
    xEl.value = point.x.toFixed(2);
    yEl.value = point.y.toFixed(2);
    yawEl.value = String(Math.round((point.yaw * 180) / Math.PI));
    if (stopEl) stopEl.value = point.stop === false ? 'pass' : 'stop';
  }

  function syncEditor() {
    if (editing === null) {
      reorderEl.hidden = true;
      return;
    }
    reorderEl.hidden = false;
    prevEl.disabled = editing === 0;
    nextEl.disabled = editing === waypoints.length - 1;
  }

  function openAdd() {
    if (locked || dialogEl.open) return;
    editing = null;
    const base = defaults?.() ?? { x: 0, y: 0, yaw: 0 };
    titleEl.textContent = '目的地を追加';
    submitEl.textContent = '目的地を追加';
    fillPoint(base);
    clearError();
    syncEditor();
    dialogEl.showModal();
    xEl.focus();
    xEl.select();
  }

  function openEdit(index) {
    if (locked || dialogEl.open || !waypoints[index]) return;
    editing = index;
    titleEl.textContent = `目的地 ${index + 1} を編集`;
    submitEl.textContent = '変更を保存';
    fillPoint(waypoints[index]);
    clearError();
    syncEditor();
    dialogEl.showModal();
    xEl.focus();
    xEl.select();
  }

  function moveEditing(delta) {
    if (locked || editing === null) return;
    const from = editing;
    const to = editing + delta;
    if (to < 0 || to >= waypoints.length) return;
    const [moved] = waypoints.splice(editing, 1);
    waypoints.splice(to, 0, moved);
    editing = to;
    update({ reason: 'move', from, to });
    fillPoint(waypoints[to]);
    titleEl.textContent = `目的地 ${to + 1} を編集`;
    syncEditor();
    onNotice?.(`目的地 ${to + 1} を${delta < 0 ? '前へ' : '後ろへ'}移動しました`);
  }

  formEl.addEventListener('submit', (event) => {
    event.preventDefault();
    if (locked) {
      showError('航行中は目的地を編集できません');
      return;
    }
    const x = readNumber(xEl);
    const y = readNumber(yEl);
    const yawDeg = readNumber(yawEl);
    clearError();
    if (![x, y, yawDeg].every(Number.isFinite)) {
      showError('x・y・向きには数値を入力してください');
      return;
    }
    if (isInside && !isInside(x, y)) {
      showError('地図の範囲外です');
      return;
    }
    const yaw = Math.atan2(
      Math.sin((yawDeg * Math.PI) / 180),
      Math.cos((yawDeg * Math.PI) / 180),
    );
    const stop = stopEl ? stopEl.value !== 'pass' : true;
    if (editing === null) {
      addPoint({ x, y, yaw, stop });
      onNotice?.(`目的地 ${waypoints.length} を追加 (${position(x, y)} m)`);
    } else {
      waypoints[editing] = { x, y, yaw, stop };
      update();
      onNotice?.(`目的地 ${editing + 1} を更新しました`);
    }
    dialogEl.close();
  });

  [xEl, yEl, yawEl].forEach((input) => input.addEventListener('input', clearError));
  cancelEl.addEventListener('click', () => dialogEl.close());
  closeEl.addEventListener('click', () => dialogEl.close());
  prevEl.addEventListener('click', () => moveEditing(-1));
  nextEl.addEventListener('click', () => moveEditing(1));
  dialogEl.addEventListener('click', (event) => {
    if (event.target === dialogEl) dialogEl.close();
  });
  dialogEl.addEventListener('close', () => {
    editing = null;
    clearError();
  });

  restore();

  return {
    add(point) {
      addPoint(point);
    },
    set(points, { force = false } = {}) {
      if (locked && !force) return;
      waypoints = points.map((point) => ({
        x: point.x,
        y: point.y,
        yaw: point.yaw,
        stop: point.stop !== false,
      }));
      update();
    },
    reverse() {
      if (locked || waypoints.length < 2) return;
      waypoints.reverse();
      update();
    },
    undo() {
      if (locked) return;
      waypoints.pop();
      update();
    },
    clear({ force = false } = {}) {
      if (locked && !force) return;
      waypoints.length = 0;
      active = null;
      completedCount = 0;
      nextResume = null;
      update();
    },
    setLocked(next) {
      locked = Boolean(next);
      listEl.querySelectorAll('.waypoint-remove').forEach((button, index) => {
        button.disabled = locked;
        button.title = locked ? '航行中は編集できません' : `${index + 1} 番目を削除`;
      });
      listEl.querySelectorAll('.waypoint-body').forEach((button, index) => {
        button.disabled = locked;
        button.title = locked ? '航行中は編集できません' : `${index + 1} 番目の目的地を編集`;
      });
      listEl.querySelectorAll('.waypoint-mode').forEach((button, index) => {
        button.disabled = locked;
        const isStop = waypoints[index]?.stop !== false;
        button.title = locked
          ? '航行中は変更できません'
          : isStop
            ? 'クリックで通過に切替'
            : 'クリックで停止に切替';
      });
      if (locked && dialogEl.open) dialogEl.close();
    },
    setProgress({ active: nextActive = null, completed = 0, nextResume: nextIdx = null } = {}) {
      const a = Number.isInteger(nextActive) ? nextActive : null;
      const c = Number.isInteger(completed) ? Math.max(0, completed) : 0;
      const n = Number.isInteger(nextIdx) ? nextIdx : null;
      if (a === active && c === completedCount && n === nextResume) return;
      active = a;
      completedCount = c;
      nextResume = n;
      applyRowStates();
      const focusIdx = active !== null ? active : nextResume;
      const item = focusIdx === null ? null : listEl.children[focusIdx];
      if (!item) return;
      const box = listEl.getBoundingClientRect();
      const rect = item.getBoundingClientRect();
      if (rect.top < box.top) listEl.scrollTop -= box.top - rect.top;
      else if (rect.bottom > box.bottom) listEl.scrollTop += rect.bottom - box.bottom;
    },
    setActive(index) {
      const next = Number.isInteger(index) ? index : null;
      if (next === active) return;
      active = next;
      applyRowStates();
    },
    list: () => waypoints.map((point) => ({ ...point })),
    count: () => waypoints.length,
    totalDistance,
    render,
    openAdd,
    openEdit,
  };
}
