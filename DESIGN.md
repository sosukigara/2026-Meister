# DESIGN.md — Meister 2026 Web UI Visual System

> Paired with `AGENTS.md` (how we build). This file defines how `ros/src/umeonigiri_webnav/webui/` looks, reads, and behaves so AI agents and contributors stay consistent without drifting into generic AI-slop templates.

## 1. Visual Direction
**Warm Swiss Grid × Field Telemetry Console** — quiet archival paper (light) or matte charcoal (dark), sharp `0px` corners, `1px` hairline structural rules, zero glassmorphism, zero drop shadows, and a single vermilion signal accent reserved for active state, E-STOP, and keyboard focus.

- **Offline-first:** Zero external font CDNs, zero third-party scripts, buildless Vanilla ES Modules for Orange Pi 5 Max.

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

## 5. Pre-Merge Verification Gate
1. `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs` passes (`fail 0`).
2. `python3 ros/src/umeonigiri_webnav/test/audit_ui.py` exits `0` (`1440×900`, `1024×768`, `768×1024`, `390×844` × `light`/`dark`, plus `Ctrl+K`, offline banner, 20-waypoint stress, and `0` external network requests).
