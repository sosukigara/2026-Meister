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
}

export function secondsSinceLastSuccess() {
  if (lastSuccessAt === null) return null;
  return (Date.now() - lastSuccessAt) / 1000;
}

async function request(path, options, timeoutMs = TIMEOUT_MS) {
  try {
    const signal =
      typeof AbortSignal.timeout === 'function' ? AbortSignal.timeout(timeoutMs) : undefined;
    const response = await fetch(path, { ...options, signal });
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
    const body = await response.json();
    consecutiveFailures = 0;
    lastSuccessAt = Date.now();
    notify(true);
    return body;
  } catch (error) {
    consecutiveFailures += 1;
    if (consecutiveFailures >= 2) notify(false);
    throw error;
  }
}

export function getJson(path, timeoutMs) {
  return request(path, { headers: { Accept: 'application/json' }, cache: 'no-store' }, timeoutMs);
}

export function postJson(path, body, timeoutMs) {
  return request(
    path,
    {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body ?? {}),
    },
    timeoutMs,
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
  const signal =
    typeof AbortSignal.timeout === 'function' ? AbortSignal.timeout(timeoutMs) : undefined;
  const headers = lastEtag ? { 'If-None-Match': lastEtag } : {};
  const response = await fetch(url, { headers, cache: 'no-store', signal });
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
