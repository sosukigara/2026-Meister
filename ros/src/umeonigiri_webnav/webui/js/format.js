// SPDX-License-Identifier: MIT
'use strict';

// Normalize -0 to 0.
function fixed(value, digits) {
  const factor = 10 ** digits;
  const rounded = Math.round(value * factor) / factor;
  return (Object.is(rounded, -0) ? 0 : rounded).toFixed(digits);
}

export function meters(value, digits = 1) {
  if (!Number.isFinite(value)) return '—';
  return fixed(value, digits);
}

export function pixels(value) {
  if (!Number.isFinite(value)) return '—';
  return `${Math.round(value)}`;
}

export function percent(value) {
  if (!Number.isFinite(value)) return '—';
  return `${Math.round(value * 100)}%`;
}

export function degrees(radians) {
  if (!Number.isFinite(radians)) return '—';
  const rounded = Math.round((radians * 180) / Math.PI);
  const deg = Object.is(rounded, -0) ? 0 : rounded;
  return `${deg > 0 ? '+' : ''}${deg}°`;
}

export function age(milliseconds) {
  if (!Number.isFinite(milliseconds)) return '—';
  if (milliseconds < 1000) return `${Math.round(milliseconds)} ms`;
  return `${(milliseconds / 1000).toFixed(1)} s`;
}

export function clock(date = new Date()) {
  const pad = (value) => String(value).padStart(2, '0');
  return `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
}

export function position(x, y) {
  if (!Number.isFinite(x) || !Number.isFinite(y)) return '—';
  return `${fixed(x, 2)}, ${fixed(y, 2)}`;
}
