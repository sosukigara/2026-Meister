// Client-side learned phrase aliases (localStorage) for 0.1 ms personalized command recall.
import { CONFIG } from './config.js';

function getStorage() {
  try {
    return typeof globalThis !== 'undefined' && globalThis.localStorage
      ? globalThis.localStorage
      : null;
  } catch {
    return null;
  }
}

export function normalizeAliasKey(text) {
  if (typeof text !== 'string') return '';
  return text.trim().replace(/[、,。!！?？\s\u3000]+/g, '').toLowerCase();
}

export function loadAliases() {
  const storage = getStorage();
  if (!storage) return {};
  try {
    const raw = storage.getItem(CONFIG.aliasStorageKey);
    if (!raw) return {};
    const parsed = JSON.parse(raw);
    return parsed && typeof parsed === 'object' && !Array.isArray(parsed) ? parsed : {};
  } catch {
    return {};
  }
}

const FORBIDDEN_ALIAS_KEYS = new Set(['__proto__', 'prototype', 'constructor']);
const RESERVED_STOP_RE = /^(?:止まれ|とまれ|止まって|とまって|ストップ|停止|緊急停止|非常停止|stop|halt|estop|e-stop)$/i;

export function saveAlias(phrase, canonicalCommandText) {
  const key = normalizeAliasKey(phrase);
  const value = typeof canonicalCommandText === 'string' ? canonicalCommandText.trim() : '';
  if (!key || FORBIDDEN_ALIAS_KEYS.has(key) || RESERVED_STOP_RE.test(key) || !value || normalizeAliasKey(value) === key) return false;
  const storage = getStorage();
  if (!storage) return false;
  try {
    const all = loadAliases();
    all[key] = value;
    // Cap stored aliases to keep localStorage tiny on mobile browsers.
    const keys = Object.keys(all);
    if (keys.length > 100) {
      delete all[keys[0]];
    }
    storage.setItem(CONFIG.aliasStorageKey, JSON.stringify(all));
    return true;
  } catch {
    return false;
  }
}

export function lookupAlias(phrase, externalAliases = null) {
  const key = normalizeAliasKey(phrase);
  if (!key || FORBIDDEN_ALIAS_KEYS.has(key)) return null;
  const map = externalAliases && typeof externalAliases === 'object' ? externalAliases : loadAliases();
  if (!Object.prototype.hasOwnProperty.call(map, key)) return null;
  const target = map[key];
  return typeof target === 'string' && target.trim() ? target.trim() : null;
}
