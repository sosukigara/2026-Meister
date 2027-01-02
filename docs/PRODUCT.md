# PRODUCT.md — Meister 2026 Operator Console

> Paired with `docs/DESIGN.md` (visual system) and `AGENTS.md` (repo root, engineering rules).

## Register
`product` — Field robotics telemetry & control console (`umeonigiri_webnav`, port `:8088`).

## Platform
- Web (buildless Vanilla ES Modules, served locally by C++17 `umeonigiri_webnav` on Orange Pi 5 Max / Ubuntu PC).
- Zero external network requests, zero CDN fonts, zero third-party analytics.
- Primary screens: 1440×900 desktop monitor, 1024×768 laptop/tablet, 390×844 mobile phone on the field.

## Users
Robotics engineers and competition operators monitoring, mapping, teleoperating, and emergency-stopping a 6-wheel 4WS rocker-bogie robot (`2026-Meister`) in labs and arenas under time pressure.

## Core Operator Tasks (Priority Order)
1. **Immediate safety (< 1 s):** Trigger or verify `E-STOP` from any screen state or viewport size.
2. **Situational awareness (< 2 s):** Read navigation mode, robot pose, velocity, arm state, camera feed, and connection freshness at a glance.
3. **Mission control:** Add/reorder/send 2D map waypoints, run full coverage, switch to manual teleop (D-pad / WASD / rocker-bogie), command 4-DOF arm grasp, or issue NLU commands.
4. **Field debugging:** Inspect vision detections, tune ROS parameters, record rosbag, and triage warnings/errors.

## Product Principles
- **Safety wins visual hierarchy:** `E-STOP` and active stop/disconnect alerts always outrank routine controls.
- **Calm by default:** Pure neutral instrument surfaces and single-pixel hairline seams; reserve saturated red (`#c81e1e`) strictly for `E-STOP` and destructive actions.
- **Honest status:** Never hide stale telemetry or server disconnect; show explicit next actions on empty and error states.
- **Keyboard & touch parity:** Every major action is reachable via `Ctrl+K` or single-key shortcuts on desktop and `>= 38px` hit targets on mobile.
