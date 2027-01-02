---
version: alpha
name: Meister Field Instrument Console
description: Field robotics telemetry and control console for operating the 2026-Meister 6-wheel rocker-bogie 4WS rover and 4-DOF arm with immediate safety clarity and zero decorative clutter.
colors:
  bg: "#0f0f0e"
  surface: "#161615"
  surface-2: "#1e1e1c"
  surface-3: "#282826"
  field-bg: "#0c0c0b"
  stage-map: "#111110"
  line: "#282826"
  line-subtle: "#1f1f1d"
  line-strong: "#3b3b37"
  ink: "#f0f0ee"
  ink-2: "#a3a39e"
  ink-3: "#92928c"
  accent-bg: "#f0f0ee"
  accent-ink: "#0f0f0e"
  cyan: "#38bdf8"
  green: "#38c985"
  amber: "#f0a429"
  red: "#f2555a"
  red-text: "#ff7b7e"
  estop-bg: "#c81e1e"
  estop-hover: "#a81818"
  estop-ink: "#ffffff"
typography:
  sans:
    fontFamily: 'system-ui, -apple-system, "SF Pro Text", "Hiragino Sans", "Noto Sans CJK JP", "Noto Sans JP", "BIZ UDPGothic", sans-serif'
  mono:
    fontFamily: '"JetBrains Mono", ui-monospace, "SF Mono", "DejaVu Sans Mono", Menlo, Consolas, monospace'
  heading:
    fontFamily: "{typography.sans.fontFamily}"
    fontSize: "14px"
    lineHeight: "1.3"
    fontWeight: 600
    letterSpacing: "-0.015em"
  body:
    fontFamily: "{typography.sans.fontFamily}"
    fontSize: "13px"
    lineHeight: "1.55"
    fontWeight: 400
  control:
    fontFamily: "{typography.sans.fontFamily}"
    fontSize: "12px"
    lineHeight: "1.3"
    fontWeight: 500
  telemetry:
    fontFamily: "{typography.mono.fontFamily}"
    fontSize: "12px"
    lineHeight: "1.3"
    fontWeight: 500
rounded:
  xs: "4px"
  sm: "6px"
  md: "8px"
  lg: "10px"
  full: "9999px"
spacing:
  xs: "4px"
  sm: "8px"
  md: "12px"
  lg: "16px"
  xl: "20px"
components:
  button-estop:
    backgroundColor: "{colors.estop-bg}"
    textColor: "{colors.estop-ink}"
    rounded: "{rounded.sm}"
    padding: "0 14px"
  button-primary:
    backgroundColor: "{colors.accent-bg}"
    textColor: "{colors.accent-ink}"
    rounded: "{rounded.sm}"
    padding: "0 14px"
  button-tonal:
    backgroundColor: "{colors.surface-2}"
    textColor: "{colors.ink}"
    rounded: "{rounded.sm}"
    padding: "0 12px"
  input-field:
    backgroundColor: "{colors.field-bg}"
    textColor: "{colors.ink}"
    rounded: "{rounded.sm}"
    padding: "0 10px"
  toolbar-dock:
    backgroundColor: "{colors.surface}"
    textColor: "{colors.ink-2}"
    rounded: "{rounded.sm}"
    padding: "4px 12px"
  dialog:
    backgroundColor: "{colors.surface}"
    textColor: "{colors.ink}"
    rounded: "{rounded.lg}"
    padding: "20px"
---

## Overview

Meister Field Instrument Console (`ros/src/umeonigiri_webnav/webui/`) serves robotics engineers and competition operators monitoring, mapping, teleoperating, and emergency-stopping a 6-wheel rocker-bogie 4WS rover equipped with a 4-DOF arm and LiDAR/camera stack (`2026-Meister`).

The visual system is derived from physical field instrumentation rather than SaaS templates: anodized black chassis panels, oscilloscope front bezels, matte drafting paper, ISO 13850 emergency-stop red, and the ROS right-handed coordinate triad (`+X` red, `+Y` green, `+Z` cyan). Everything runs locally as buildless Vanilla ES Modules with zero external network requests and zero `backdrop-filter`.

## Colors

- **Neutral structure (60/30/10):** Routine surfaces, dividers, navigation, and primary monochrome CTAs stay strictly achromatic so live warnings and emergency stop commands win attention in under one second.
- **Sole saturated fill (`estop-bg: #c81e1e`):** Reserved exclusively for `E-STOP` (`#ffffff` ink, `5.74:1`). Routine stop/cancel buttons stay neutral at rest and tint red only on hover.
- **Status cues (dots and text only):** `--green`, `--amber`, `--red`, and `--cyan` communicate live state through a geometric dot paired with plain text (never boxed pill soup or color alone).
- **ROS 3D coordinate axes:** The 2D origin crosshair and 3D arm gizmo consume `--red` (`X`), `--green` (`Y`), and `--cyan` (`Z`) directly from CSS tokens so both themes stay readable.
- **Contrast floor:** Every text pair meets WCAG 2.2 AA `>= 4.5:1` across both appearances; interactive boundaries meet `>= 3:1`. Dark `--ink-3` (`#92928c`) achieves `5.88:1` on `--surface` (`#161615`) and `4.79:1` on `--surface-3` (`#282826`). Light `--ink-3` (`#61615c`) achieves `6.23:1` on `--surface` (`#ffffff`) and `4.70:1` on `--surface-3` (`#e0e0db`).

## Themes

`js/theme.js` owns explicit theme preference (`system` / `light` / `dark`, persisted under `meister.theme.v1` in `localStorage`, defaulting to `system`), updates `data-theme`, `color-scheme`, and the single `<meta name="theme-color">`, and dispatches `meister:themechange` so `js/map_view.js` and `js/arm_view3d.js` re-read tokens immediately.

| Token | Dark (default / `:root`) | Light (`:root[data-theme="light"]`) | Role |
| --- | --- | --- | --- |
| `--bg` | `#0f0f0e` | `#f2f2f0` | Viewport base and canvas backdrop |
| `--surface` | `#161615` | `#ffffff` | Top bar, toolbars, inspector, dialogs |
| `--surface-2` | `#1e1e1c` | `#eaeae6` | Subtle hover, recessed controls, secondary buttons |
| `--surface-3` | `#282826` | `#e0e0db` | Active tab, selected toggle, pressed segment |
| `--field-bg` | `#0c0c0b` | `#f8f8f6` | Inset text inputs and selects |
| `--stage-map` | `#111110` | `#f0f0ed` | 2D map canvas backdrop before map reception |
| `--line` | `#282826` | `#dfdfda` | Primary single-pixel structural seams |
| `--line-subtle` | `#1f1f1d` | `#ebebea` | Quiet internal row dividers |
| `--line-strong` | `#3b3b37` | `#c7c7c0` | High-clarity borders, focus context, active seams |
| `--ink` | `#f0f0ee` | `#141413` | Primary labels, values, headings (`15.87:1` / `18.43:1`) |
| `--ink-2` | `#a3a39e` | `#50504c` | Secondary labels and inactive icons (`7.15:1` / `8.10:1`) |
| `--ink-3` | `#92928c` | `#61615c` | Metadata, hints, placeholders (`5.88:1` / `6.23:1`) |
| `--accent-bg` / `--accent-ink` | `#f0f0ee` / `#0f0f0e` | `#181817` / `#ffffff` | Monochrome primary CTA and active switch (`16.81:1` / `17.77:1`) |
| `--cyan` | `#38bdf8` | `#0369a1` | ROS `+Z` axis and active info dot (`8.45:1` / `5.93:1`) |
| `--green` | `#38c985` | `#157a4a` | OK dot, ROS `+Y` axis, completion (`8.50:1` / `5.36:1`) |
| `--amber` / `--amber-text` | `#f0a429` / `#f0a429` | `#8a5000` / `#7c4700` | Warning dot and text (`8.66:1` / `6.51:1`) |
| `--red` / `--red-text` | `#f2555a` / `#ff7b7e` | `#c81e1e` / `#b91c1c` | Fault dot, ROS `+X` axis, danger hover (`5.37:1` / `6.47:1`) |
| `--estop-bg` / `--estop-hover` / `--estop-ink` | `#c81e1e` / `#a81818` / `#ffffff` | `#c81e1e` / `#a81818` / `#ffffff` | Sole saturated fill button (`5.74:1`) |
| `meta[name="theme-color"]` | `#0f0f0e` | `#f2f2f0` | Browser chrome match |
| Map LUT (unknown / wall / free) | `#1c1c1a` / `#f0f0ee` / `#111110` | `#e6e6e2` / `#141413` / `#ffffff` | Canvas 2D OccupancyGrid retheme LUT |

## Typography

- **Offline-first local stacks:** Zero external font CDNs. `--font-sans` pairs system grotesque with Japanese UI gothic faces; `--font-mono` is reserved strictly for live coordinates, telemetry numerics, timestamps, ROS topics, and keyboard caps.
- **Size discipline:** Fixed operational `px` scale — `11px` floor for compact labels/badges, `12px` for controls and telemetry, `13px` for body copy, `14–15px` for panel/dialog headings, and `16px` on form inputs at `<= 640px` or coarse pointers to prevent iOS Safari auto-zoom.
- **Japanese (`lang="ja"`) typesetting:**
  - `font-feature-settings: "palt"` on headings, panel titles, dialog titles, and tabs; `text-wrap: balance` on headings.
  - Prose, descriptions, toasts, and empty states use unitless `line-height: 1.55–1.65`, `word-break: auto-phrase`, and `text-wrap: pretty`.
  - No italic styling on Japanese text. Use full-width punctuation (`、。「」`); omit trailing `。` on labels, buttons, and titles.
  - Use `overflow-wrap: anywhere` (not `word-break: break-all`) for long ROS node/parameter identifiers.
  - Apply `font-variant-numeric: tabular-nums` to all live coordinates, speeds, distances, timers, and badges.
- **Separator discipline:** Avoid middle dots (`·`) and em dashes (`—`) as metadata separators in UI copy; separate adjacent metadata with spacing, `/`, or Japanese parentheses (`（）`). Standalone `—` remains valid solely as a missing-value placeholder.

## Layout

- **Unified top command bar (`.cmd-bar`):** `44px` height on desktop (`> 640px`). Houses brand mark, 5 primary mode tabs (`自律`, `手動`, `アーム`, `指令`, `ログ`), the always-visible 5-cell telemetry strip (`自律`, `位置`, `速度`, `アーム`, `カメラ` — idle cells render quietly instead of collapsing the bar), utility icon buttons (`32×32px`), recording toggle, and `E-STOP`.
- **Two-pane workbench (`.workbench`):**
  - **Left focus pane (`.map-pane`):** Flex-grows to fill remaining width. Houses the docked `40px` top map toolbar (single-seam borderless tray + right coordinate/zoom readout), full-bleed Canvas 2D viewport with compact bottom-right zoom cluster, and docked `48px` bottom mission action bar (`経由地を走行`, `全面を探索`, `走行を停止`, and inline map-save form).
  - **Resizable splitter (`.splitter`):** `7px` hit target with `1px` visual seam, keyboard-focusable (`role="separator"`).
  - **Right inspector dock (`.inspector-dock`):** `360px` default width (`--dock-w: 360px`), resizable via splitter. Stacks the collapsible camera preview card above the active-tab control pane.
- **Camera-primary mode (`.is-cam-primary`):** Expands the camera preview to full workbench height on the left and keeps a `236px` map PiP above the inspector on the right. Inside the PiP, `.map-overlay`, `.map-action-dock`, `.map-zoom-pill`, and `.map-status-chip` stay hidden so controls never overlap.
- **Responsive progression (strict single cascade order):**
  - `<= 1320px`: Hide telemetry cell secondary notes (`.sb-n`).
  - `<= 1160px`: Hide `.telemetry-strip`; wrap `.map-action-dock` and clear `.save-inline` left divider.
  - `<= 1040px`: Stack workbench vertically; raise interactive hit targets to `>= 38px`.
  - `<= 820px`: Hide `.mode-tag` and tighten top tab padding.
  - `<= 640px`: Move mode tabs to a fixed `52px` bottom bar (`safe-area-inset-bottom` aware); wrap `.cmd-bar` cleanly with `.bar-right` on a full-width top-bordered second row (no orphan vertical dividers); stack `.map-action-dock` cleanly with no left border on `.save-inline`; flip `.map-zoom-pill` to a horizontal row using `border-left` dividers (no `border-top`); enforce `>= 44px` touch targets and `16px` inputs; zero horizontal overflow down to `375px`.
- **Z-index scale:** `--z-base: 1`, `--z-hud: 10`, `--z-chrome: 20`, `--z-toast: 40`, `--z-modal: 50`.

## Elevation & Depth

- **Zero `backdrop-filter`:** Strictly prohibited across the entire console for smooth rendering on Orange Pi 5 Max (`audit_ui.py` asserts `blur=0`).
- **One coherent depth strategy:** Dark mode relies on crisp `1px` structural borders and quiet surface luminance steps (`#0f0f0e` → `#161615` → `#1e1e1c` → `#282826`) without heavy drop shadows. Light mode pairs white panels (`#ffffff`) against a matte neutral ground (`#f2f2f0`) with restrained neutral shadows on floating overlays (`zoom cluster`, `toasts`, `dialogs`).
- **Scroll containment:** Every scrollable container (`.route-scroll`, `.teleop-scroll`, `.event-log`, `.cmd-history`, `#pane-arm`, `.maps-list`, `.param-list`, `.cmd-palette-list`, `.dialog`) sets `overscroll-behavior: contain` so reaching the end never drags the outer viewport.

## Shapes

Use a concentric rounding scale (`outerRadius = innerRadius + padding`) and eliminate legacy `2px`/`3px` mixed corners:

- `4px` (`--r-xs`): Micro tags, compact status chips, inner switch thumbs.
- `6px` (`--r-sm`): Buttons, text inputs, selects, tab items, tool buttons, command chips.
- `8px` (`--r-md`): Grouped floating trays (zoom cluster), command cards, decision rows, toasts.
- `10px` (`--r-lg`): Dialogs and command palette.
- `9999px` (`--r-full`): Status dots, range thumbs, waypoint order badges, origin crosshair ring.

## Components

- **Button hierarchy:** `E-STOP` (sole saturated red solid) > `Primary` (monochrome high-contrast solid) > `Tonal / Outline` (bordered neutral surface) > `Ghost` (borderless only inside dedicated toolbars or with subtle frame in mixed sub-bars so controls stay distinct from static labels) > `Restrained Danger` (neutral at rest, red tint on hover). All interactive buttons provide `default`, `hover`, `active` (`scale(0.98)`), `focus-visible` (`2px` solid ring), and `disabled` states.
- **Switches & controls:** Every visible toggle switch carries an explicit short visual label (`配信`, `検出時停止`, `操作有効`) in addition to its `aria-label`. Text inputs use `--field-bg` (slightly darker/inset than surrounding `--surface`).
- **Single-seam toolbars:** `.map-layer-pill` sits transparently inside `.map-toolbar` with borderless inactive controls; active controls use `--surface-3` + `--line-strong` (`6px` radius) with no inset bottom underline bar.
- **Sub-bars:** Keep status readout and primary controls on clean single rows. In `#pane-teleop`, place motor power buttons and controller/keyboard checkboxes in a dedicated `.teleop-toolbar` directly beneath `.sub-bar` rather than wrapping three lines inside one bar.
- **Empty & honest states:** Never display fake table headers over an empty list. Empty and error states explain what is missing and offer one concrete next action. Never emit `undefined` into logs or `document.title`. Avoid repeating identical `待機` / `待機中` labels side by side.
- **Shared primitives (`webui/js/`):** Reuse `theme.js`, `notification_stack.js`, `events.js`, `progress_steps.js`, `working_pill.js`, `decision_inbox.js`, `command_card.js`, `empty_state.js`, `cmd_palette.js`, `shortcuts.js`, and `motion_kit.js`. Map affectUI `--aui-*` variables strictly to Meister semantic tokens.
- **Motion & pointer hygiene:** `120–160ms cubic-bezier(0.2, 0, 0, 1)` on color, background, border, or opacity; never `transition: all`, never `ease-in`, never bounce/spring, never animate layout properties. Wrap `:hover` rules in `@media (hover: hover) and (pointer: fine)` and set `-webkit-tap-highlight-color: transparent` on tap targets. Honor `@media (prefers-reduced-motion: reduce)` by disabling transforms and animations.

## Do's and Don'ts

- **Do** define every color, radius, and z-index via canonical CSS custom properties and keep `style.css` in a single, clean cascade order (base rules before `@media` queries).
- **Do** keep `map_view.js` (Canvas 2D) and `arm_view3d.js` (Three.js) synchronized to `meister:themechange` with zero per-frame `getComputedStyle` calls.
- **Do** preserve all DOM IDs, ARIA roles, keyboard shortcuts (`1–5`, `F`, `T`, `G`, `Z`, `Shift+S`, `D`, `R`, `P`, `Y`, `Ctrl+K`, `Esc`), and offline-first Vanilla ES Module boundaries.
- **Don't** introduce legacy Material Design tokens (`--md-sys-*`), hardcoded slate hexes, or appended end-of-file override patches that break mobile `@media` cascades.
- **Don't** use refused AI defaults: `SD1` cream/terracotta, `SD2` acid-green on black, `SD4` tracked ALL-CAPS eyebrows / middle dots (`·`) / em-dash (`—`) metadata chrome, `SD9` blue-slate/navy grounds, `C1`/`C2`/`C5`/`C6`/`C10`/`C11` indigo/glow/gradient/orb flourishes, `L10` decorative CSS background grid patterns, or `K7` missing `:focus-visible` outlines.
- **Don't** use `backdrop-filter`, external font/icon CDNs, emojis as UI icons, or bundlers/build steps.

### Pre-Merge Verification Gate

1. `node .agents/skills/avoid-ai-design/scripts/detect.mjs ros/src/umeonigiri_webnav/webui/` (`P0 0`, `P1 0`, `L10 0`).
2. `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs` (`fail 0`).
3. `python3 ros/src/umeonigiri_webnav/test/audit_ui.py` (exits `0` across `1440×900`, `1024×768`, `768×1024`, `390×844`, `375×812` × `light`/`dark`, `overflow=False`, `blur=0`, `tinyBtns=0`, `lowCR=0`, `err=0`, `Ctrl+K`, offline+20wp, cam-primary PiP, explicit theme persistence/OS override, and `0` external network requests).
