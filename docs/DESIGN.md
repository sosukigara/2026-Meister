# DESIGN.md — Meister 2026 Web UI Visual System

> Paired with `AGENTS.md` (repo root, how we build) and `docs/PRODUCT.md` (what operators need). This file defines how `ros/src/umeonigiri_webnav/webui/` looks, reads, and behaves: a calm, high-contrast **monochrome instrument console** (Vercel Geist / Linear / Figma discipline) where red is reserved strictly for `E-STOP` and destructive actions.

## 1. Visual Direction & Anti-Slop Principles
- **Pure neutral monochrome:** Zero generic Tailwind blue CTAs, zero tinted translucent bordered pills/buttons, zero box-in-box nesting inside floating toolbars or inspector panels.
- **One saturated fill:** `E-STOP` (`#c81e1e`) is the sole saturated solid button across the entire interface so safety hierarchy is instant (`< 1 s`).
- **Bare statuses:** Status indicators use a crisp geometric dot + plain text — never boxed pill soup.
- **Single-seam toolbars:** Floating map trays (`.map-layer-pill`, `.map-overlay`, `.map-action-dock`, `.map-zoom-pill`) share `40px` height on desktop (`46px` on mobile) with borderless internal controls separated by space and at most one hairline divider.
- **Offline-first & zero blur:** Zero external font CDNs, zero third-party scripts, **zero `backdrop-filter`** for smooth Orange Pi 5 Max performance.
- **Explicit theme control:** `js/theme.js` owns `system` / `light` / `dark` (`meister.theme.v1` in `localStorage`, default `system`), sets `data-theme`, `color-scheme`, and `meta[name="theme-color"]` (`#f5f5f5` / `#0a0a0a`), and dispatches `meister:themechange`.
- **affectUI token bridge & primitives:** `style.css` maps the shared `--aui-*` tokens (`.agents/skills/affectui/theming.md`) directly to Meister's theme-switching variables so `working_pill.js` (8-ray spinner), `command_card.js` (auto-open on error, chevron, duration), `decision_inbox.js`, `progress_steps.js`, `notification_stack.js`, and `empty_state.js` inherit light/dark contrast automatically.

## 2. Color Tokens (WCAG AA >= 4.5:1 Verified)

### Dark Mode (default / `:root[data-theme="dark"]`)
| Token | Value | Role |
| --- | --- | --- |
| `--bg` | `#0a0a0a` | Canvas / map backdrop |
| `--surface` | `#111111` | Rail, top bar, inspector, floating trays, dialogs |
| `--surface-2` | `#181818` | Subtle hover / recessed surface |
| `--surface-3` | `#242424` | Active tab / selected control surface |
| `--line` / `--line-subtle` / `--line-strong` | `#242424` / `#1b1b1b` / `#333333` | Subtle single-pixel structural seams |
| `--ink` / `--ink-2` / `--ink-3` | `#ededed` / `#9b9b9b` / `#848484` | Text hierarchy (`--ink-3 >= 5.1:1`) |
| `--accent-bg` / `--accent-ink` | `#ededed` / `#0a0a0a` | Monochrome primary CTA (`17:1`) & active switch |
| `--cyan` / `--green` / `--amber` / `--red` | `#38bdf8` / `#3ecf8e` / `#f5a623` / `#f2555a` | Dots, text states, 3D XYZ axes only |
| `--estop-bg` / `--estop-ink` | `#c81e1e` / `#ffffff` | Sole saturated fill button (`>= 5.6:1`) |

### Light Mode (`:root[data-theme="light"]`)
| Token | Value | Role |
| --- | --- | --- |
| `--bg` | `#f5f5f5` | Canvas / map backdrop |
| `--surface` | `#ffffff` | Rail, top bar, inspector, floating trays, dialogs |
| `--surface-2` | `#f2f2f2` | Subtle hover / recessed surface |
| `--surface-3` | `#e8e8e8` | Active tab / selected control surface |
| `--line` / `--line-subtle` / `--line-strong` | `#e5e5e5` / `#efefef` / `#d4d4d4` | Subtle single-pixel structural seams |
| `--ink` / `--ink-2` / `--ink-3` | `#111111` / `#555555` / `#636363` | Text hierarchy (`--ink-3 >= 5.5:1`) |
| `--accent-bg` / `--accent-ink` | `#171717` / `#ffffff` | Monochrome primary CTA (`17:1`) & active switch |
| `--cyan` / `--green` / `--amber` / `--red` | `#0369a1` / `#157f4b` / `#9a5b00` / `#c81e1e` | Dots, text states, 3D XYZ axes (`>= 4.5:1`) |
| `--estop-bg` / `--estop-ink` | `#c81e1e` / `#ffffff` | Sole saturated fill button (`>= 5.6:1`) |

## 3. Typography & Japanese Typesetting (`lang="ja"`)
- **UI Sans fallback:** `"Inter", "DM Sans", "Noto Sans JP", "Noto Sans CJK JP", "Hiragino Sans", system-ui, sans-serif`
- **Telemetry Mono fallback:** `"JetBrains Mono", "Noto Mono", ui-monospace, "SF Mono", "DejaVu Sans Mono", Menlo, monospace`
- **Minimum font sizes:** `11px` for numeric badges/labels; `>= 11.5–13px` for controls and body copy.
- **Japanese rules:** `line-height: 1.65`, `word-break: auto-phrase`, `text-wrap: pretty` on prose; `font-feature-settings: "palt"` on headings/labels; `text-wrap: balance` on headings; `tabular-nums` on telemetry/coords/timers.

## 4. Layout, Motion & Interaction Budget
- **Desktop (`> 1040px`):** `68px` left rail + single `50px` top bar + full-bleed 2D map with borderless-interior floating trays (`40px` tall) + `408px` resizable right inspector (hairline full-bleed sections, zero nested card boxes).
- **Camera-primary mode (`.is-cam-primary`):** Full-height camera left, `236px` map PiP + inspector right (`.map-overlay`, dock, zoom, and status chip hidden in PiP).
- **Responsive (`<= 1040px` / `<= 640px`):** Horizontal scrollable top tab bar, wrapped command bar, `>= 38×38px` touch targets, `46px` aligned map trays, zero overflow down to `375px`.
- **Motion:** `120–160ms cubic-bezier(0.2, 0, 0, 1)` + crisp `scale(0.98)` press feedback; disabled under `prefers-reduced-motion: reduce`.
- **Z-index scale:** `--z-base: 1`, `--z-hud: 10`, `--z-chrome: 20`, `--z-toast: 40`, `--z-modal: 50`.

## 5. Pre-Merge Verification Gate
1. `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs` passes (`fail 0`).
2. `python3 ros/src/umeonigiri_webnav/test/audit_ui.py` exits `0` (`1440×900`, `1024×768`, `768×1024`, `390×844`, `375×812` × `light`/`dark`, `overflow=False`, `blur=0`, `tinyBtns=0`, `lowCR=0`, `err=0`, `Ctrl+K`, offline+20wp, cam-primary PiP non-overlap, explicit theme toggle/reload/cycle, explicit light under OS dark, and `0` external network requests).
