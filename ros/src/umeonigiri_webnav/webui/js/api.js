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

async function request(path, options, timeoutMs = TIMEOUT_MS, externalSignal) {
  const { signal, cleanup } = buildSignal(timeoutMs, externalSignal);
  let response;
  try {
    response = await fetch(path, { ...options, signal });
  } catch (error) {
    if (!externalSignal?.aborted) {
      markUnreachable();
    }
    throw error;
  } finally {
    cleanup?.();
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
}

export function getJson(path, timeoutMs, signal) {
  return request(
    path,
    { headers: { Accept: 'application/json' }, cache: 'no-store' },
    timeoutMs,
    signal,
  );
}

export async function fetchJsonIfChanged(path, lastEtag, timeoutMs = TIMEOUT_MS) {
  const { signal, cleanup } = buildSignal(timeoutMs, undefined);
  const headers = { Accept: 'application/json' };
  if (lastEtag) headers['If-None-Match'] = lastEtag;
  let response;
  try {
    response = await fetch(path, { headers, cache: 'no-store', signal });
  } catch (error) {
    markUnreachable();
    throw error;
  } finally {
    cleanup?.();
  }
  markReachable();
  if (response.status === 304) {
    return { unchanged: true, etag: lastEtag };
  }
  if (!response.ok) {
    throw new Error(`${path} が ${response.status} を返しました`);
  }
  const etag = response.headers.get('ETag') || null;
  const data = await response.json();
  return { unchanged: false, etag, data };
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
  const headers = lastEtag ? { 'If-None-Match': lastEtag } : {};
  let response;
  try {
    response = await fetch(url, { headers, cache: 'no-store', signal });
  } catch (error) {
    markUnreachable();
    throw error;
  } finally {
    cleanup?.();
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
}
