---
name: canvas-2d-telemetry
description: Build and optimize high-frequency HTML5 Canvas 2D visualizations (occupancy grids, LiDAR scans, robot poses, trajectories, waypoints) for embedded robotics consoles. Use when editing `map_view.js` or any 2D Canvas renderer targeting smooth interaction on constrained hardware like Orange Pi 5 Max without `backdrop-filter` or GC churn.
license: MIT
compatibility: Works in any agent that reads agentskills.io SKILL.md files. Targets buildless Vanilla ES Modules and HTML5 Canvas 2D.
metadata:
  author: 2026-Meister
  version: "1.0.0"
  tags: canvas 2d telemetry map lidar robotics performance vanilla-js
  agentskills_spec: "1.0"
---

# Canvas 2D Telemetry & Map Rendering

Build crisp, low-overhead 2D Canvas renderers for live robotics maps, sensor overlays, and interactive waypoint editors.

## When to Use
- Modifying `ros/src/umeonigiri_webnav/webui/js/map_view.js` or adding 2D Canvas overlays.
- Debugging frame drops, blurry HiDPI rendering, coordinate drift, or pointer hit-testing issues.

## Core Engineering Rules

### 1. DPR & Resize Discipline
- Resize backing stores (`canvas.width = Math.round(cssW * dpr)`, `canvas.height = Math.round(cssH * dpr)`) only inside a `ResizeObserver` or when `dpr` / container bounds actually change — never inside the `requestAnimationFrame` draw loop.
- Apply `ctx.setTransform(dpr, 0, 0, dpr, 0, 0)` at the start of each frame so all drawing coordinates remain in CSS pixels.

### 2. World ↔ Screen Coordinate Transforms
- Keep a single pure pair of `worldToScreen(wx, wy)` and `screenToWorld(sx, sy)` helpers using explicit camera center `(camX, camY)` and `pixelsPerMeter`.
- Clamp zoom (`ZOOM_MIN`..`ZOOM_MAX`) and zoom around the pointer anchor so wheel/pinch zoom feels locked to the cursor.
- Use `shortestAngleDiff(from, to)` (`atan2(sin(d), cos(d))`) before interpolating yaw angles to prevent `±π` wrap-around jumps.

### 3. On-Demand & Smoothed Render Loops
- Prefer dirty-flag scheduling (`requestRender()`) over an idle 60fps spin loop when telemetry is static.
- When smoothing robot pose (`ROBOT_SMOOTH_TAU_S`), use frame-rate-independent exponential decay (`1 - Math.exp(-dt / tau)`) and snap immediately when distance exceeds `ROBOT_SNAP_DIST_M`.
- Stop the animation loop once pose error falls below epsilon (`ROBOT_EPS_DIST_M`, `ROBOT_EPS_YAW_RAD`) to save CPU/battery on field laptops and Orange Pi 5 Max.

### 4. Draw Call & GC Hygiene
- Cache parsed CSS color tokens (`getComputedStyle(document.documentElement).getPropertyValue(...)`) in a palette object; refresh only on `meister:themechange` rather than calling `getComputedStyle` per frame.
- Batch strokes/fills of the same color into a single `beginPath()` / `stroke()` pass (e.g., grid lines, LiDAR points).
- Avoid allocating temporary objects or arrays inside tight point-cloud loops; reuse typed arrays or preallocated buffers where practical.
- Cap trail history (`TRAIL_MAX_POINTS`) and filter by minimum spatial spacing (`TRAIL_MIN_SPACING`) so long runs never grow unboundedly.

### 5. Pointer, Touch & Keyboard Parity
- Distinguish clicks from pans using a pixel drag threshold (`DRAG_THRESHOLD_PX`).
- Use `PointerEvent` (`pointerdown`, `pointermove`, `pointerup`, `pointercancel`) with `setPointerCapture` for reliable mouse and touch dragging.
- Provide generous hit radii (`MARKER_HIT_RADIUS >= 14px`) for waypoints and guard keyboard pan shortcuts when text inputs have focus.
