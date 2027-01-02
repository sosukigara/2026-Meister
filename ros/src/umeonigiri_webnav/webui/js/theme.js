// SPDX-License-Identifier: MIT
// Explicit theme preference state machine (system / light / dark).
// Persists to localStorage and exposes the resolved theme through
// `document.documentElement.dataset.theme` plus a `meister:themechange` event.

export const THEME_STORAGE_KEY = 'meister.theme.v1';
export const THEME_PREFS = ['system', 'light', 'dark'];

const THEME_COLORS = { light: '#f2f2f0', dark: '#0f0f0e' };
const NEXT_PREF = { system: 'light', light: 'dark', dark: 'system' };

export function normalizeThemePref(pref) {
  return THEME_PREFS.includes(pref) ? pref : 'system';
}

export function resolveTheme(pref, systemPrefersDark) {
  const normalized = normalizeThemePref(pref);
  if (normalized === 'dark') { return 'dark'; }
  if (normalized === 'light') { return 'light'; }
  return systemPrefersDark === true ? 'dark' : 'light';
}

export function readThemePref(storage = defaultStorage()) {
  try {
    if (!storage || typeof storage.getItem !== 'function') { return 'system'; }
    const stored = storage.getItem(THEME_STORAGE_KEY);
    return THEME_PREFS.includes(stored) ? stored : 'system';
  } catch {
    return 'system';
  }
}

function defaultStorage() {
  try {
    return typeof globalThis !== 'undefined' ? globalThis.localStorage ?? null : null;
  } catch {
    return null;
  }
}

function defaultRoot() {
  return typeof document !== 'undefined' ? document.documentElement : null;
}

function resolveMatchMedia(matchMedia) {
  if (typeof matchMedia === 'function') { return matchMedia; }
  try {
    if (typeof globalThis !== 'undefined' && typeof globalThis.matchMedia === 'function') {
      return globalThis.matchMedia.bind(globalThis);
    }
    const win = typeof globalThis !== 'undefined' ? globalThis.window : null;
    if (win && typeof win.matchMedia === 'function') { return win.matchMedia.bind(win); }
  } catch {
    // Fall through to "no matchMedia available".
  }
  return null;
}

function systemPrefersDark(matchMedia) {
  try {
    const mm = resolveMatchMedia(matchMedia);
    if (!mm) { return false; }
    const mql = mm('(prefers-color-scheme: dark)');
    return Boolean(mql && mql.matches === true);
  } catch {
    return false;
  }
}

function updateThemeColorMeta(resolved) {
  if (typeof document === 'undefined' || typeof document.querySelector !== 'function') { return; }
  const meta = document.querySelector('meta[name="theme-color"]');
  if (!meta || typeof meta.setAttribute !== 'function') { return; }
  meta.setAttribute('content', THEME_COLORS[resolved] || THEME_COLORS.light);
}

function dispatchThemeChange(detail) {
  try {
    if (typeof window === 'undefined' || typeof window.dispatchEvent !== 'function') { return; }
    if (typeof CustomEvent !== 'function') { return; }
    window.dispatchEvent(new CustomEvent('meister:themechange', { detail }));
  } catch {
    // CustomEvent/window may be absent in unit-test environments.
  }
}

export function applyTheme(pref, { root, storage, matchMedia } = {}) {
  const normalized = normalizeThemePref(pref);
  const resolved = resolveTheme(normalized, systemPrefersDark(matchMedia));
  const targetRoot = root !== undefined ? root : defaultRoot();
  const targetStorage = storage !== undefined ? storage : defaultStorage();

  try {
    if (targetStorage && typeof targetStorage.setItem === 'function') {
      targetStorage.setItem(THEME_STORAGE_KEY, normalized);
    }
  } catch {
    // Storage may be unavailable (privacy mode / fake DOM); theme still applies in memory.
  }

  if (targetRoot) {
    if (targetRoot.dataset) { targetRoot.dataset.theme = resolved; }
    else if (typeof targetRoot.setAttribute === 'function') {
      targetRoot.setAttribute('data-theme', resolved);
    }
    if (targetRoot.style) { targetRoot.style.colorScheme = resolved; }
    else if (typeof targetRoot.setAttribute === 'function') {
      targetRoot.setAttribute('style', `color-scheme: ${resolved}`);
    }
  }

  updateThemeColorMeta(resolved);
  return { pref: normalized, resolved };
}

export function initTheme({ root, storage, matchMedia } = {}) {
  const targetRoot = root !== undefined ? root : defaultRoot();
  const targetStorage = storage !== undefined ? storage : defaultStorage();
  const mm = resolveMatchMedia(matchMedia);

  let mql = null;
  try {
    mql = mm ? mm('(prefers-color-scheme: dark)') : null;
  } catch {
    mql = null;
  }

  let pref = readThemePref(targetStorage);
  let current = applyTheme(pref, { root: targetRoot, storage: targetStorage, matchMedia: mm });

  function applyAndNotify(nextPref, notify) {
    pref = normalizeThemePref(nextPref);
    current = applyTheme(pref, { root: targetRoot, storage: targetStorage, matchMedia: mm });
    if (notify) dispatchThemeChange({ pref, resolved: current.resolved });
    return { pref, resolved: current.resolved };
  }

  const onSystemChange = () => {
    if (pref !== 'system') { return; }
    applyAndNotify('system', true);
  };

  if (mql && typeof mql.addEventListener === 'function') {
    mql.addEventListener('change', onSystemChange);
  }

  return {
    getPref: () => pref,
    getResolved: () => current.resolved,
    setPref: (nextPref) => applyAndNotify(nextPref, true),
    cycle: () => applyAndNotify(NEXT_PREF[pref] || 'system', true),
    dispose: () => {
      if (mql && typeof mql.removeEventListener === 'function') {
        mql.removeEventListener('change', onSystemChange);
      }
    },
  };
}

export function isDarkTheme() {
  const root = defaultRoot();
  const attr = root && root.dataset ? root.dataset.theme : undefined;
  if (attr === 'dark') { return true; }
  if (attr === 'light') { return false; }
  return systemPrefersDark();
}

export function onThemeChange(handler) {
  if (typeof handler !== 'function') return () => {};
  try {
    if (typeof window === 'undefined' || typeof window.addEventListener !== 'function') {
      return () => {};
    }
    const listener = (event) => {
      const detail = event && event.detail;
      if (!detail) { return; }
      handler({ pref: detail.pref, resolved: detail.resolved });
    };
    window.addEventListener('meister:themechange', listener);
    return () => {
      try {
        window.removeEventListener('meister:themechange', listener);
      } catch {
        // Ignore teardown failures.
      }
    };
  } catch {
    return () => {};
  }
}
