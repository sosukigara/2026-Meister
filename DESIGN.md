# DESIGN.md — Meister 2026 Web UI Visual System

> Paired with `AGENTS.md` (how we build) and `PRODUCT.md` (what operators need). This file defines how `ros/src/umeonigiri_webnav/webui/` looks, reads, and behaves so contributors stay consistent with a high-craft **Precision Instrument Console** aesthetic inspired by `ui-skills.com` (`baseline-ui`, `fixing-accessibility`, `fixing-motion-performance`, `choreograph`, `web-design-guidelines`, `dashboard-design`).

## 1. Visual Direction
**Precision Instrument Console** — calm neutral zinc surfaces (dark default / crisp light), a single Cobalt interactive accent (`#2563eb` / `#60a5fa`) separated from danger red (`#c81e1e` reserved strictly for E-STOP and destructive states), subtle concentric radii (`4–12px`), lightweight functional elevation shadows (`box-shadow`), **zero `backdrop-filter` / blur** (Orange Pi 5 Max performance budget), and clear 3D axis separation (X red, Y green, Z blue).

- **Offline-first:** Zero external font CDNs, zero third-party scripts, buildless Vanilla ES Modules for Orange Pi 5 Max.
- **Explicit theme control:** `js/theme.js` owns the `system` / `light` / `dark` preference (`meister.theme.v1` in `localStorage`, default `system`). It writes `document.documentElement.dataset.theme` (`light` | `dark`), `color-scheme`, and the single `meta[name="theme-color"]` (`#f4f4f5` / `#09090b`), and dispatches `meister:themechange` on `window`. CSS tokens use `:root[data-theme="light"]` / base dark tokens with `@media (prefers-color-scheme: light)` fallback on `:root:not([data-theme])`.

## 2. Color Tokens (WCAG AA >= 4.5:1 Verified)

### Dark Mode (default / `:root[data-theme="dark"]`)
| Token | Value | Role |
| --- | --- | --- |
| `--bg` | `#09090b` | Canvas / map backdrop |
| `--surface` | `#111113` | Rail, top bar, inspector, floating HUD, dialogs |
| `--surface-2` | `#18181b` | Sub-panels, metadata strips, cards |
| `--surface-3` | `#222226` | Hover / elevated control states |
| `--line` / `--line-subtle` / `--line-strong` | `#27272c` / `#1d1d21` / `#3c3c44` | Hairline structural borders |
| `--ink` / `--ink-2` / `--ink-3` | `#fafafa` / `#b4b4bd` / `#90909c` | Text hierarchy (`--ink-3 >= 5.5:1`) |
| `--accent` / `--accent-bg` | `#60a5fa` / `#2563eb` | Active navigation, primary actions, sliders, focus |
| `--cyan` / `--green` / `--amber` / `--red` | `#38bdf8` / `#34d399` / `#fbbf24` / `#f87171` | Telemetry & 3D axis states |
| `--estop-bg` / `--estop-ink` | `#c81e1e` / `#ffffff` | Emergency stop (`>= 5.6:1`) |

### Light Mode (`:root[data-theme="light"]`)
| Token | Value | Role |
| --- | --- | --- |
| `--bg` | `#f4f4f5` | Canvas / map backdrop |
| `--surface` | `#ffffff` | Rail, top bar, inspector, floating HUD, dialogs |
| `--surface-2` | `#f4f4f5` | Sub-panels, metadata strips, cards |
| `--surface-3` | `#e8e8ec` | Hover / elevated control states |
| `--line` / `--line-subtle` / `--line-strong` | `#e4e4e7` / `#ededf0` / `#c8c8d0` | Hairline structural borders |
| `--ink` / `--ink-2` / `--ink-3` | `#09090b` / `#52525b` / `#595962` | Text hierarchy (`--ink-3 >= 6.1:1`) |
| `--accent` / `--accent-bg` | `#1d4ed8` / `#2563eb` | Active navigation, primary actions, sliders, focus |
| `--cyan` / `--green` / `--amber` / `--red` | `#0369a1` / `#166534` / `#92400e` / `#b91c1c` | Telemetry & 3D axis states (`>= 4.5:1`) |
| `--estop-bg` / `--estop-ink` | `#c81e1e` / `#ffffff` | Emergency stop (`>= 5.6:1`) |

## 3. Typography & Japanese Typesetting (`lang="ja"`)
- **UI Sans fallback:** `"Inter", "DM Sans", "Noto Sans JP", "Noto Sans CJK JP", "Hiragino Sans", system-ui, sans-serif`
- **Telemetry Mono fallback:** `"JetBrains Mono", "Noto Mono", ui-monospace, "SF Mono", "DejaVu Sans Mono", Menlo, monospace`
- **Minimum font sizes:** `11px` for numeric badges/labels; `>= 11.5–13px` for controls and body copy.
- **Japanese prose rules:**
  - `line-height: 1.65`, `word-break: auto-phrase`, `text-wrap: pretty` on descriptive copy, empty states, help items, and toasts.
  - `font-feature-settings: "palt"` on headings, panel titles, dialog titles, and rail labels.
  - `text-wrap: balance` on headings.
  - `font-variant-numeric: tabular-nums` on live telemetry, coordinates, distances, and timers.

## 4. Shell Layout, Elevation & Motion Budget
- **Desktop (`> 1040px`):** `68px` left vertical navigation rail + single `50px` top command bar (brand, calm telemetry strip, REC, E-STOP) + full-bleed 2D map with lightweight floating HUDs + `408px` resizable right inspector (camera + active phase pane).
- **Camera-primary mode (`.is-cam-primary`):** Full-height camera feed on left, compact `236px` map PiP + inspector on right (`.map-overlay`, dock, zoom, and status chip hidden in PiP so controls never overlap).
- **Responsive (`<= 1040px` / `<= 640px`):** Horizontal scrollable top tab bar, wrapped two-row command bar, full-width inspector, `>= 38×38px` touch targets, zero horizontal overflow down to `375px`.
- **Elevation & Radii:** `--r-xs: 4px`, `--r-sm: 6px`, `--r-md: 8px`, `--r-lg: 12px`, `--r-full: 9999px`; restrained `--shadow-xs/sm/lg`; **zero `backdrop-filter`**.
- **Z-index scale:** `--z-base: 1`, `--z-hud: 10`, `--z-chrome: 20`, `--z-toast: 40`, `--z-modal: 50`.
- **Motion:** `120–160ms cubic-bezier(0.2, 0, 0, 1)` on compositor/small local surfaces only. Sliding rail indicator derives orientation from layout (`flexDirection`). Always honor `@media (prefers-reduced-motion: reduce)`.

## 4.1 Primitives (affectUI-aligned, buildless Vanilla ES Modules)
| Primitive | Module | Used by |
| --- | --- | --- |
| Explicit theme state machine | `js/theme.js` | `app.js` (`#btn-theme`, `Y`, palette), `map_view.js`, `arm_view3d.js` |
| Notification stack | `js/notification_stack.js` | `js/events.js` (`toast`, `report`, `undoable`) |
| Progress tracker | `js/progress_steps.js` | `js/arm_panel.js` (`#arm-progress` around `#arm-pipeline`) |
| Working pill | `js/working_pill.js` | `js/command_panel.js` (`#cmd-working-pill`) |
| Decision inbox | `js/decision_inbox.js` | `js/command_panel.js` (`#cmd-candidates`) |
| Command card | `js/command_card.js` | `js/command_panel.js` (`#cmd-history`) |
| Empty state | `js/empty_state.js` | event log, command history, saved maps, detections, node parameters |

- **Container queries:** `.inspector-dock`, `.deck-panel`, and `.cam-panel` use `container-type: inline-size` with `@container (max-width: 360px)` wrapping rules.

## 5. Pre-Merge Verification Gate
1. `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs` passes (`fail 0`).
2. `python3 ros/src/umeonigiri_webnav/test/audit_ui.py` exits `0` (`1440×900`, `1024×768`, `768×1024`, `390×844`, `375×812` × `light`/`dark`, `overflow=False`, `blur=0`, `tinyBtns=0`, `lowCR=0`, `err=0`, `Ctrl+K`, offline+20wp, cam-primary PiP non-overlap, explicit theme toggle/reload/cycle, explicit light under OS dark, and `0` external network requests).
