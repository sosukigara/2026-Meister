// SPDX-License-Identifier: MIT
'use strict';

const listeners = new Set();
let consecutiveFailures = 0;
let lastSuccessAt = null;
// Edge-triggered online/offline state to avoid redundant DOM updates.
let reportedOnline = true;
const TIMEOUT_MS = 5000;

function notify(online) {
  if (online === reportedOnline) return;
  reportedOnline = online;
  listeners.forEach((listener) => listener(online));
}

export function onConnectionChange(listener) {
  listeners.add(listener);
  listener(reportedOnline);
  return () => {
    listeners.delete(listener);
  };
}

export function secondsSinceLastSuccess() {
  if (lastSuccessAt === null) return null;
  return (Date.now() - lastSuccessAt) / 1000;
}

function buildSignal(timeoutMs, externalSignal) {
  const hasTimeout = Number.isFinite(timeoutMs) && timeoutMs > 0;
  if (externalSignal && hasTimeout) {
    if (typeof AbortSignal.timeout === 'function' && typeof AbortSignal.any === 'function') {
      return {
        signal: AbortSignal.any([externalSignal, AbortSignal.timeout(timeoutMs)]),
        cleanup: null,
      };
    }
    const controller = new AbortController();
    const onExternalAbort = () => controller.abort(externalSignal.reason);
    if (externalSignal.aborted) {
      controller.abort(externalSignal.reason);
    } else {
      externalSignal.addEventListener('abort', onExternalAbort, { once: true });
    }
    const timer = setTimeout(() => {
      controller.abort(new DOMException('Request timed out', 'TimeoutError'));
    }, timeoutMs);
    return {
      signal: controller.signal,
      cleanup: () => {
        clearTimeout(timer);
        externalSignal.removeEventListener('abort', onExternalAbort);
      },
    };
  }
  if (externalSignal) {
    return { signal: externalSignal, cleanup: null };
  }
  if (hasTimeout && typeof AbortSignal.timeout === 'function') {
    return { signal: AbortSignal.timeout(timeoutMs), cleanup: null };
  }
  if (hasTimeout) {
    const controller = new AbortController();
    const timer = setTimeout(() => {
      controller.abort(new DOMException('Request timed out', 'TimeoutError'));
    }, timeoutMs);
    return {
      signal: controller.signal,
      cleanup: () => clearTimeout(timer),
    };
  }
  return { signal: undefined, cleanup: null };
}

function markReachable() {
  consecutiveFailures = 0;
  lastSuccessAt = Date.now();
  notify(true);
}

function markUnreachable() {
  consecutiveFailures += 1;
  if (consecutiveFailures >= 2) notify(false);
}

let syncedSessionToken = '';

function ensureAuthSessionCookie(token) {
  if (!token || token === syncedSessionToken || typeof fetch !== 'function') return;
  syncedSessionToken = token;
  fetch('/api/auth/session', {
    method: 'POST',
    headers: { Authorization: `Bearer ${token}` },
  }).catch(() => {
    if (syncedSessionToken === token) syncedSessionToken = '';
  });
}

function getAuthHeaders(extra = {}, path = '') {
  let token = '';
  try {
    token = window.sessionStorage?.getItem('meister_webui_token') || '';
  } catch {
    token = '';
  }
  const headers = { ...extra };
  if (token && !headers.Authorization) {
    headers.Authorization = `Bearer ${token}`;
  }
  if (token && path !== '/api/auth/session') {
    ensureAuthSessionCookie(token);
  }
  return headers;
}

async function request(path, options, timeoutMs = TIMEOUT_MS, externalSignal) {
  const { signal, cleanup } = buildSignal(timeoutMs, externalSignal);
  try {
    const headers = getAuthHeaders(options?.headers || {}, path);
    let response;
    try {
      response = await fetch(path, { ...options, headers, signal });
    } catch (error) {
      if (!externalSignal?.aborted) {
        markUnreachable();
      }
      throw error;
    }
    // Receiving any HTTP response proves the server is reachable.
    markReachable();

    if (!response.ok) {
      let reason = '';
      try {
        const body = await response.json();
        if (body && typeof body.error === 'string' && body.error.length > 0) {
          reason = body.error;
        }
      } catch {
      }
      throw new Error(reason || `${path} が ${response.status} を返しました`);
    }
    return await response.json();
  } finally {
    // Keep the timeout armed through body decoding as well as the initial fetch, and always
    // clean up fallback timers/abort listeners after the whole request settles.
    cleanup?.();
  }
}

export function getJson(path, timeoutMs, signal) {
  return request(
    path,
    { headers: { Accept: 'application/json' }, cache: 'no-store' },
    timeoutMs,
    signal,
  );
}

export function postJson(path, body, timeoutMs, signal) {
  return request(
    path,
    {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body ?? {}),
    },
    timeoutMs,
    signal,
  );
}

export function deleteJson(path, timeoutMs) {
  return request(
    path,
    {
      method: 'DELETE',
      headers: { Accept: 'application/json' },
    },
    timeoutMs,
  );
}

// Fetch map PNG bypassing the browser's in-memory <img> cache while preserving
// zero-byte ETag/304 revalidation so live SLAM updates render without reload.
export async function fetchMapImage(url, lastEtag, timeoutMs = TIMEOUT_MS) {
  const { signal, cleanup } = buildSignal(timeoutMs, undefined);
  const headers = getAuthHeaders(lastEtag ? { 'If-None-Match': lastEtag } : {});
  try {
    let response;
    try {
      response = await fetch(url, { headers, cache: 'no-store', signal });
    } catch (error) {
      markUnreachable();
      throw error;
    }
    markReachable();
    if (response.status === 304) {
      return { unchanged: true, etag: lastEtag };
    }
    if (!response.ok) {
      throw new Error(`${url} が ${response.status} を返しました`);
    }
    const etag = response.headers.get('ETag') || null;
    const blob = await response.blob();
    if (typeof createImageBitmap === 'function') {
      const image = await createImageBitmap(blob);
      return { unchanged: false, etag, image };
    }
    const objectUrl = URL.createObjectURL(blob);
    const image = await new Promise((resolve, reject) => {
      const img = new Image();
      img.onload = () => {
        URL.revokeObjectURL(objectUrl);
        resolve(img);
      };
      img.onerror = () => {
        URL.revokeObjectURL(objectUrl);
        reject(new Error('地図画像のデコードに失敗しました'));
      };
      img.src = objectUrl;
    });
    return { unchanged: false, etag, image };
  } finally {
    cleanup?.();
  }
}
