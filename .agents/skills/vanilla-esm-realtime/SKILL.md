---
name: vanilla-esm-realtime
description: Architect and test buildless Vanilla ES Module web UIs with real-time HTTP/SSE telemetry, edge-triggered offline detection, bounded DOM updates, and Node.js unit tests without bundlers or external CDNs. Use when editing `webui/js/*.js`, `api.js`, `events.js`, or `test_webui_unit.mjs`.
license: MIT
compatibility: Works in any agent that reads agentskills.io SKILL.md files. Targets modern browsers and Node.js 18+ (`node --test`).
metadata:
  author: 2026-Meister
  version: "1.0.0"
  tags: vanilla-js esm realtime telemetry offline polling sse testing
  agentskills_spec: "1.0"
---

# Buildless Vanilla ESM & Real-Time Telemetry UI

Maintain fast, deterministic, zero-bundler Vanilla ES Module frontends backed by local robotics HTTP/SSE endpoints.

## When to Use
- Adding or refactoring modules under `ros/src/umeonigiri_webnav/webui/js/`.
- Changing telemetry polling, timeout/abort handling, offline banners, or event logs.
- Writing unit tests in `ros/src/umeonigiri_webnav/test/test_webui_unit.mjs`.

## Core Engineering Rules

### 1. Buildless ES Module Boundaries
- Use standard relative ES module imports (`import { ... } from './format.js';`) with explicit `.js` extensions; never introduce npm bundlers, JSX, TypeScript build steps, or external CDN URLs.
- Keep each module focused on one responsibility (`AGENTS.md` R1) and export factory functions (`createXxx({ ...deps })`) that accept DOM elements and callbacks rather than querying global `document` at module evaluation time. That keeps modules trivially testable in Node.js without JSDOM.

### 2. Resilient Networking & Offline Detection (`api.js` Pattern)
- Always attach timeouts (`AbortSignal.timeout` with `AbortController` fallback) to fetch calls so hung robot links never wedge UI state.
- Track `lastSuccessAt` and `consecutiveFailures`, and notify listeners on **edge transitions** (`online !== reportedOnline`) so steady-state polls do not trigger redundant DOM mutations.
- Surface stale/offline state honestly (`#offline`, `#offline-age`) with automatic recovery on the next successful response.

### 3. Bounded DOM & Event Hygiene
- Never allow unbounded lists (logs, toast stacks, telemetry tables): cap stored entries (`MAX_ENTRIES`) and paginate or slice visible rows.
- Use `el.replaceChildren(...)` and `document.createElement(...)` with `textContent` — never `innerHTML` with untrusted or ROS-sourced strings.
- Prefer event delegation on list containers and clean up listeners/timers via returned `dispose()` / `unsubscribe()` functions or `AbortController`.
- Auto-scroll log views only when the user is already near the bottom (`scrollHeight - scrollTop - clientHeight < threshold`).

### 4. Unit Testing Without a Browser
- Keep pure logic (kinematics, formatting, NLU parsing, coordinate math, state reducers) free of DOM globals so `node --test` can import and test ES modules directly.
- When testing DOM-interacting modules in `test_webui_unit.mjs`, pass minimal stub objects via dependency injection rather than adding heavy test-runner dependencies.
