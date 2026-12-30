# DESIGN.md — Meister 2026 Web UI Visual System

> Paired with `AGENTS.md` (how we build). This file defines how `ros/src/umeonigiri_webnav/webui/` looks, reads, and behaves so AI agents and contributors stay consistent without drifting into generic AI-slop templates.

## 1. Visual Direction
**Warm Swiss Grid × Field Telemetry Console** — quiet archival paper (light) or matte charcoal (dark), sharp `0px` corners, `1px` hairline structural rules, zero glassmorphism, zero drop shadows, and a single vermilion signal accent reserved for active state, E-STOP, and keyboard focus.

- **Offline-first:** Zero external font CDNs, zero third-party scripts, buildless Vanilla ES Modules for Orange Pi 5 Max.
- **Explicit theme control:** `js/theme.js` owns the `system` / `light` / `dark` preference (`meister.theme.v1` in `localStorage`, default `system`). It writes `document.documentElement.dataset.theme` (`light` | `dark`) plus `color-scheme` and the single `meta[name="theme-color"]`, and dispatches `meister:themechange` on `window`. CSS tokens are selector-based (`:root[data-theme="light"]` / base dark tokens) with a `@media (prefers-color-scheme: light)` fallback for `:root:not([data-theme])`, so an explicit preference always wins over the OS scheme in tokens, `.btn-estop`, the 2D map LUT (`js/map_view.js`), and the 3D arm materials (`js/arm_view3d.js`). `#btn-theme` in the rail cycles `system -> light -> dark -> system`; the `Y` shortcut and the command-palette entry (`toggleTheme`) invoke the same cycle.

## 2. Color Tokens (WCAG AA >= 4.5:1 Verified)

### Light Mode (`prefers-color-scheme: light`)
| Token | Value | Role |
| --- | --- | --- |
| `--sw-paper` | `#f5f4ef` | Primary background |
| `--sw-paper-alt` | `#eceae2` | Secondary panel / map-empty surface |
| `--sw-paper-pure` | `#faf9f5` | Input fields, dialogs, raised flat buttons |
| `--sw-ink` | `#141413` | Primary text and strong rules |
| `--sw-ink-2` | `#52514c` | Secondary text |
| `--sw-ink-3` | `#5a5851` | Muted labels / telemetry keys (`>= 5.6:1`) |
| `--sw-rule` | `#c8c5bc` | Structural `1px` hairline borders |
| `--sw-vermilion` | `#c82e22` | Active accent, focus ring, E-STOP |

### Dark Mode (`prefers-color-scheme: dark`)
| Token | Value | Role |
| --- | --- | --- |
| `--sw-paper` | `#141413` | Primary background |
| `--sw-paper-alt` | `#1b1b19` | Secondary panel / map-empty surface |
| `--sw-paper-pure` | `#1f1f1d` | Rail, command bar, dialogs |
| `--sw-ink` | `#f5f4ef` | Primary text |
| `--sw-ink-3` | `#9e9b93` | Muted labels / telemetry keys (`>= 5.5:1`) |
| `--sw-vermilion` | `#ff6e5e` | Text/border accent on dark (`>= 5.5:1`) |
| `.btn-estop` bg | `#b8261a` | High-contrast emergency stop with `#faf9f5` text |

## 3. Typography & Japanese Typesetting (`lang="ja"`)
- **UI Sans fallback:** `"DM Sans", "Noto Sans JP", "Noto Sans CJK JP", "Hiragino Sans", sans-serif`
- **Telemetry Mono fallback:** `"Noto Mono", ui-monospace, "SF Mono", "DejaVu Sans Mono", Menlo, monospace`
- **Minimum font sizes:** `11.5px` for labels/keys, `11px` for numeric badges only. Never use `< 11px` text.
- **Japanese prose rules:**
  - Use `line-height: 1.65` on descriptive copy, empty states, help items, and toasts; keep UI chrome/headings tight (`1.2–1.35`).
  - Use `font-feature-settings: "palt"` on Japanese headings, panel titles, dialog titles, and tab labels.
  - Use `word-break: auto-phrase` (progressive enhancement) for natural Japanese line breaks; avoid `word-break: break-all` (use `overflow-wrap: anywhere` for long identifiers/parameter names).
  - Always set `font-variant-numeric: tabular-nums` on live telemetry, coordinates, distances, and timers.

## 4. Layout, Motion & Interaction Budget
- **Zero-slop hard bans:** No `box-shadow`, no `backdrop-filter`, no decorative gradients, no `border-radius > 0`, no pill soup, no `scale()` / bounce / spring hover/active animations.
- **Motion:** `120–160ms cubic-bezier(0.2, 0, 0, 1)` on color/border/background transitions only. Always honor `@media (prefers-reduced-motion: reduce)`.
- **Hit targets:** `>= 32×32px` on desktop; `>= 38×38px` at `@media (max-width: 1040px)`.
- **Focus:** `2px solid var(--sw-vermilion)` with `2px` offset on `:focus-visible`.
- **Keyboard & UX:** `Ctrl+K` / `Cmd+K` command palette (`js/cmd_palette.js`), max-3 hover-pausable toasts (`js/events.js`), drag-and-drop + `Alt+↑`/`↓` waypoint reorder (`js/waypoints.js`).

## 4.1 Primitives (affectUI-aligned, buildless Vanilla ES Modules)
Each behavior lives in one module under `webui/js/`; styles stay centralized in `webui/style.css`.

| Primitive | Module | Used by |
| --- | --- | --- |
| Explicit theme state machine | `js/theme.js` | `app.js` (`#btn-theme`, `Y`, palette), `map_view.js`, `arm_view3d.js` |
| Notification stack (max-visible, front-only a11y, hover/focus pause, single-shot action) | `js/notification_stack.js` | `js/events.js` (`toast`, `report`, `undoable`) |
| Progress tracker (`role="progressbar"`, `aria-valuetext="<n> / <total> 工程完了"`) | `js/progress_steps.js` | `js/arm_panel.js` (`#arm-progress` around `#arm-pipeline`) |
| Working pill (spinner / check glyph via `data-state`, elapsed `Ns` / `Nm NNs` / `Nh NNm`) | `js/working_pill.js` | `js/command_panel.js` (`#cmd-working-pill`) |
| Decision inbox (two real buttons per candidate, single `onDecide` per decision, `role="status"` confirmation) | `js/decision_inbox.js` | `js/command_panel.js` (`#cmd-candidates`) |
| Command card (expandable parsed JSON, retry only for failed entries, optional clipboard copy) | `js/command_card.js` | `js/command_panel.js` (`#cmd-history`) |
| Empty state (icon tile, title, optional text/action, `bare` / `tall`) | `js/empty_state.js` | event log, command history, saved maps, detections, node parameters |

- **Container-query adaptation:** `.inspector-dock`, `.deck-panel`, and `.cam-panel` are `container-type: inline-size`. `@container (max-width: 360px)` lets `.panel-head`, `.sub-bar`, `.cmd-input-row`, and decision action rows wrap instead of overflowing, without hiding or disabling any control or touching fixed overlays (`.toasts`, dialogs, `#offline`).
- **Reduced motion:** new transitions use `120–160ms` with the existing `EASE` curves; the spinner rotation and all new transitions are disabled under `@media (prefers-reduced-motion: reduce)`.

## 5. Pre-Merge Verification Gate
1. `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs` passes (`fail 0`).
2. `python3 ros/src/umeonigiri_webnav/test/audit_ui.py` exits `0` (`1440×900`, `1024×768`, `768×1024`, `390×844`, `375×812` × `light`/`dark`, plus `Ctrl+K`, offline banner, 20-waypoint stress, the explicit-theme toggle/reload/cycle edge check, explicit light under OS dark, and `0` external network requests).
