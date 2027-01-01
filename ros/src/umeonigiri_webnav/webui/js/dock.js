// SPDX-License-Identifier: MIT
'use strict';

const WIDTH_KEY = 'meister.dock.width.v4';
const CAM_KEY = 'meister.cam.collapsed.v3';
const MIN_DOCK_W = 340;
const MAX_DOCK_W = 640;

export function createDock({
  dockEl,
  splitterEl,
  workbenchEl,
  stageSwapBtn,
  camPanelEl,
  camCollapseBtn,
  tabButtons,
  tabPanes,
  warnBadgeEl,
  jumpButtons,
  onTabChange,
}) {
  let activeTab = 'route';
  let unreadWarns = 0;
  let userSwapped = false;

  function applyWidth(px) {
    if (!dockEl) return;
    const clamped = Math.max(MIN_DOCK_W, Math.min(MAX_DOCK_W, Math.round(px)));
    dockEl.style.width = `${clamped}px`;
    try {
      window.localStorage?.setItem(WIDTH_KEY, String(clamped));
    } catch {
    }
  }

  try {
    const savedW = Number(window.localStorage?.getItem(WIDTH_KEY));
    if (Number.isFinite(savedW) && savedW >= MIN_DOCK_W && savedW <= MAX_DOCK_W) {
      dockEl.style.width = `${savedW}px`;
    }
  } catch {
  }

  function setCamCollapsed(collapsed) {
    if (!camPanelEl || !camCollapseBtn) return;
    camPanelEl.classList.toggle('is-collapsed', collapsed);
    camCollapseBtn.setAttribute('aria-expanded', String(!collapsed));
    camCollapseBtn.title = collapsed ? 'カメラ枠を展開' : 'カメラ枠を折りたたむ';
    try {
      window.localStorage?.setItem(CAM_KEY, collapsed ? '1' : '0');
    } catch {
    }
  }

  if (camPanelEl && camCollapseBtn) {
    try {
      if (window.localStorage?.getItem(CAM_KEY) === '1') setCamCollapsed(true);
    } catch {
    }
    camCollapseBtn.addEventListener('click', () => {
      setCamCollapsed(!camPanelEl.classList.contains('is-collapsed'));
    });
  }

  if (workbenchEl && stageSwapBtn) {
    stageSwapBtn.addEventListener('click', () => {
      const swapped = workbenchEl.classList.toggle('is-cam-primary');
      userSwapped = true;
      stageSwapBtn.setAttribute('aria-pressed', String(swapped));
      stageSwapBtn.classList.toggle('is-active', swapped);
      stageSwapBtn.textContent = swapped ? 'マップに戻す' : '主画面入替';
      if (swapped && camPanelEl?.classList.contains('is-collapsed')) {
        setCamCollapsed(false);
      }
      window.dispatchEvent(new Event('resize'));
    });
  }

  function setCamPrimary(primary) {
    if (!workbenchEl || !stageSwapBtn) return;
    const isNow = workbenchEl.classList.contains('is-cam-primary');
    if (isNow === primary) return;
    workbenchEl.classList.toggle('is-cam-primary', primary);
    stageSwapBtn.setAttribute('aria-pressed', String(primary));
    stageSwapBtn.classList.toggle('is-active', primary);
    stageSwapBtn.textContent = primary ? 'マップに戻す' : '主画面入替';
    if (primary && camPanelEl?.classList.contains('is-collapsed')) {
      setCamCollapsed(false);
    }
    window.dispatchEvent(new Event('resize'));
  }

  // Focus mode: toggle inspector dock collapse via `]` key
  window.addEventListener('keydown', (event) => {
    const tag = event.target?.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || event.target?.isContentEditable) return;
    if (event.key === ']' && !event.ctrlKey && !event.metaKey && !event.altKey && workbenchEl) {
      workbenchEl.classList.toggle('is-dock-collapsed');
      window.dispatchEvent(new Event('resize'));
    }
  });

  function renderWarnBadge() {
    if (!warnBadgeEl) return;
    warnBadgeEl.hidden = unreadWarns === 0;
    warnBadgeEl.textContent = unreadWarns > 99 ? '99+' : String(unreadWarns);
  }

  function setTab(name) {
    if (!tabPanes[name]) return;
    const prevTab = activeTab;
    activeTab = name;
    Object.entries(tabButtons).forEach(([key, btn]) => {
      if (!btn) return;
      const active = key === name;
      btn.classList.toggle('is-active', active);
      btn.setAttribute('aria-selected', String(active));
      btn.setAttribute('tabindex', active ? '0' : '-1');
    });
    Object.entries(tabPanes).forEach(([key, pane]) => {
      if (!pane) return;
      const active = key === name;
      pane.hidden = !active;
      pane.classList.toggle('is-active', active);
    });
    if (name === 'log' && unreadWarns > 0) {
      unreadWarns = 0;
      renderWarnBadge();
    }
    // Mission-First auto stage focus unless the operator explicitly swapped the stage.
    if (!userSwapped) {
      if (name === 'teleop' || name === 'arm') {
        setCamPrimary(true);
      } else if (name === 'route') {
        setCamPrimary(false);
      }
    }
    if (prevTab !== name) {
      onTabChange?.(name, prevTab);
    }
  }

  const tabOrder = Object.keys(tabButtons).filter((key) => Boolean(tabButtons[key]));
  Object.entries(tabButtons).forEach(([key, btn]) => {
    btn?.addEventListener('click', () => setTab(key));
    btn?.addEventListener('keydown', (event) => {
      const idx = tabOrder.indexOf(key);
      if (idx < 0) return;
      let nextIdx = -1;
      if (event.key === 'ArrowRight') nextIdx = (idx + 1) % tabOrder.length;
      else if (event.key === 'ArrowLeft') nextIdx = (idx - 1 + tabOrder.length) % tabOrder.length;
      else if (event.key === 'Home') nextIdx = 0;
      else if (event.key === 'End') nextIdx = tabOrder.length - 1;
      if (nextIdx < 0) return;
      event.preventDefault();
      const nextKey = tabOrder[nextIdx];
      setTab(nextKey);
      tabButtons[nextKey]?.focus();
    });
  });

  jumpButtons.forEach((btn) => {
    const target = btn?.dataset?.jumpTab;
    if (target) btn.addEventListener('click', () => setTab(target));
  });

  if (splitterEl && dockEl) {
    let dragging = false;
    let startX = 0;
    let startW = 440;

    splitterEl.addEventListener('pointerdown', (event) => {
      if (event.button !== 0) return;
      dragging = true;
      startX = event.clientX;
      startW = dockEl.getBoundingClientRect().width;
      splitterEl.classList.add('is-dragging');
      splitterEl.setPointerCapture(event.pointerId);
      event.preventDefault();
    });

    splitterEl.addEventListener('pointermove', (event) => {
      if (!dragging) return;
      applyWidth(startW + (startX - event.clientX));
    });

    const endDrag = (event) => {
      if (!dragging) return;
      dragging = false;
      splitterEl.classList.remove('is-dragging');
      if (splitterEl.hasPointerCapture?.(event.pointerId)) {
        splitterEl.releasePointerCapture(event.pointerId);
      }
    };
    splitterEl.addEventListener('pointerup', endDrag);
    splitterEl.addEventListener('pointercancel', endDrag);

    splitterEl.addEventListener('keydown', (event) => {
      const cur = dockEl.getBoundingClientRect().width;
      if (event.key === 'ArrowLeft') {
        applyWidth(cur + 32);
        event.preventDefault();
      } else if (event.key === 'ArrowRight') {
        applyWidth(cur - 32);
        event.preventDefault();
      }
    });
  }

  return {
    setTab,
    currentTab: () => activeTab,
    notifyWarn() {
      if (activeTab === 'log') return;
      unreadWarns += 1;
      renderWarnBadge();
    },
  };
}
