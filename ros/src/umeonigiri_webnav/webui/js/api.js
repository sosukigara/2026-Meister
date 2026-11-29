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
  return request(path, { headers: { Accept: 'application/json' } }, timeoutMs);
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
