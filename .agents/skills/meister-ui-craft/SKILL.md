---
name: meister-ui-craft
description: Design, build, audit, and polish the Meister 2026 Web UI (`ros/src/umeonigiri_webnav/webui/`) with zero AI slop and strict alignment to `DESIGN.md` and `PRODUCT.md`. Use whenever creating, editing, refactoring, or reviewing any HTML, CSS, JS, or Canvas/WebGL UI under `umeonigiri_webnav/webui/`. Combines the vendored `avoid-ai-design` v0.7.0 scanner (75 rules, A1–A5 app checks) with Meister's Monochrome Instrument Console visual system, Japanese (`lang="ja"`) CJK typesetting, non-bouncy motion engineering, offline-first ES module rules, and the Playwright audit gate.
license: MIT
compatibility: Works in any agent that reads agentskills.io SKILL.md files (dsh, OpenCode, Pi, Codex CLI, Cursor, Claude Code). Optional Node 18+ for unit tests and `avoid-ai-design/scripts/detect.mjs`, and Python 3 + Playwright for `audit_ui.py`.
metadata:
  author: 2026-Meister
  version: "2.0.0"
  tags: ui design anti-slop webui robotics monochrome japanese telemetry
  agentskills_spec: "1.0"
---

# Meister UI Craft — Anti-Slop & Monochrome Instrument Console

Build, audit, and refine `ros/src/umeonigiri_webnav/webui/` so every view feels like a purpose-built robotics instrument console — never an AI-generated SaaS dashboard template.

## Authority & Precedence

This skill coordinates UI engineering without duplicating source-of-truth specs (`AGENTS.md` R2):
1. **`docs/DESIGN.md`** — Authoritative visual system (**Meister Field Instrument Console**, Google DESIGN.md format, industrial achromatic tokens, typography, layout, motion, z-index, verification gate).
2. **`docs/PRODUCT.md`** — Authoritative operator task priority (`E-STOP < 1 s` > situational awareness `< 2 s` > mission control > field debugging).
3. **`AGENTS.md`** (repo root) — Repo engineering rules (especially R1 file splitting, R2 single source of truth, R6 pre-push review, R10 honest verification, R13 worktree-only edits).
4. **`.agents/skills/avoid-ai-design/` (`v0.7.0`)** — Zero-dependency static slop scanner (`scripts/detect.mjs`, 75 rules, 93 catalog tells incl. `A1`–`A5` post-login product UI checks).

> **`DESIGN.md` always wins** over any generic anti-slop heuristic. For example, `DESIGN.md` intentionally uses `"Inter"` / `"JetBrains Mono"` in the local fallback chain and crisp `scale(0.98)` press feedback — do not fight documented tokens; mark intentional choices with `avoid-ai-design-ignore: <ID>` if the scanner flags them.

## Mode Selection

- **`polish` (default for existing screens):** Fix audited slop tells, layout bugs, and craft gaps while strictly preserving the existing Monochrome Instrument Console palette, tokens, layout, and working behavior.
- **`audit` (read-only):** Scan, inspect, and output a `PASS` / `REVISE` / `ESCALATE` verdict with concrete locations and fixes without editing files. Use when asked to "audit", "review", or "scan only".
- **`build` (new panel/control):** Derive layout from the operator task in `PRODUCT.md`, reuse existing primitives and tokens from `DESIGN.md`, then run the full verification gate.

## Workflow

Execute in this order. Never skip steps 1, 2, or 6.

### 1. Scope & Read Real Files
- Work strictly inside a git worktree (`.worktrees/<topic>`, `AGENTS.md` R13). Never edit `main` directly.
- Read `docs/DESIGN.md`, `docs/PRODUCT.md`, and the exact target files under `ros/src/umeonigiri_webnav/webui/` (`index.html`, `style.css`, and relevant `js/*.js`) before proposing or editing code.
- Map the change to one concrete operator task in `PRODUCT.md` and check adjacent views/modes (normal map view, `.is-cam-primary` camera-primary PiP mode, light/dark themes, narrow mobile widths).

### 2. Baseline AI-Slop Scan
Run the vendored zero-dependency `avoid-ai-design` v0.7.0 scanner (75 rules, incl. `A1`–`A5` app/dashboard checks):

```bash
node .agents/skills/avoid-ai-design/scripts/detect.mjs ros/src/umeonigiri_webnav/webui/
```

Pass specific files for targeted reviews. Treat scanner output as the code-certain half only; visual hierarchy, spacing rhythm, and Japanese line breaks must be verified via `audit_ui.py` / rendered screenshots in step 6.

### 3. Design & Anti-Slop Ruleset

#### A. Hard Bans (Zero Tolerance)
- **No generic AI/SaaS slop:** Zero Tailwind-blue CTAs, zero purple/indigo/aurora gradients, zero tinted translucent bordered pill soup, zero box-in-box nesting inside floating toolbars or inspector panels, zero decorative hero/KPI card grids inside the console.
- **Zero `backdrop-filter`:** Banned across the entire UI for smooth Orange Pi 5 Max rendering (`audit_ui.py` enforces `blur=0`).
- **Zero external runtime dependencies:** No Google Fonts CDNs, no external icon CDNs, no third-party scripts, no build/bundler steps. Everything runs offline as buildless Vanilla ES Modules.
- **No decorative noise or fabricated content:** No emojis as UI icons/status markers, no filler icons/sparklines inside numeric readouts, no decorative `01/02/03` numbering, no eyebrow labels (`<small>LABEL</small>` + `h2`), no hype microcopy (`革新的`, `次世代`, `シームレス`, `Elevate`, `Command Center`). Never invent fake telemetry or overwrite live ROS bindings.

#### B. Monochrome Instrument Console & Color Tokens (`DESIGN.md` §1–§2)
- Use only the documented CSS tokens (`--bg`, `--surface`, `--surface-2`, `--surface-3`, `--line`, `--line-subtle`, `--line-strong`, `--ink`, `--ink-2`, `--ink-3`, `--accent-bg`, `--accent-ink`, `--cyan`, `--green`, `--amber`, `--red`, `--estop-bg`, `--estop-ink`). Never hardcode raw hex values when a token exists.
- **One saturated fill:** `E-STOP` (`--estop-bg: #c81e1e`, `--estop-ink: #ffffff`, `>= 5.6:1`) is the sole saturated solid button across the entire interface so safety hierarchy resolves in `< 1 s`.
- **Bare statuses:** Show status with a crisp geometric dot + plain text — never boxed pill badges. Reserve `--cyan` / `--green` / `--amber` / `--red` strictly for dots, text states, and 3D XYZ axes.
- **WCAG AA >= 4.5:1** in both dark (`:root[data-theme="dark"]`) and light (`:root[data-theme="light"]`). Respect `js/theme.js` (`system` / `light` / `dark`) and keep `js/map_view.js` and `js/arm_view3d.js` synced via `meister:themechange`.

#### C. Typography & Japanese (`lang="ja"`) Typesetting (`DESIGN.md` §3 + CJK Rules)
- **Local fallback stacks:**
  - Sans: `"Inter", "DM Sans", "Noto Sans JP", "Noto Sans CJK JP", "Hiragino Sans", system-ui, sans-serif`
  - Mono: `"JetBrains Mono", "Noto Mono", ui-monospace, "SF Mono", "DejaVu Sans Mono", Menlo, monospace`
- **Fixed `rem`/`px` operational scale (no fluid `clamp()`):** `11px` floor for numeric badges/labels; `>= 11.5–13px` for controls and body copy.
- **Japanese prose & chrome:**
  - `line-height: 1.65`, `word-break: auto-phrase`, `text-wrap: pretty`, `line-break: strict` on Japanese prose/descriptions/toasts/empty states; keep headings/chrome tight (`1.2–1.35`).
  - `font-feature-settings: "palt"` on headings, panel titles, dialog titles, and tab labels; `text-wrap: balance` on headings.
  - **No italic** on Japanese text. Use full-width Japanese punctuation (`、。「」`); keep `。` on full sentences, omit on labels/buttons/titles.
  - Use `overflow-wrap: anywhere` (not `word-break: break-all`) for long ROS topic/parameter names.
  - Always set `font-variant-numeric: tabular-nums` and consistent decimal precision on live telemetry, coordinates, distances, and timers.

#### D. Layout, Single-Seam Toolbars & Primitive Reuse (`DESIGN.md` §4)
- **Single-seam toolbars:** Docked map toolbar (`.map-toolbar`, `40px` desktop / `46px` mobile) hosts `.map-layer-pill` as a borderless transparent tray with `6px` rounded buttons (`--surface-3` + `--line-strong` when active, no inset bottom underline bar).
- **Inspector & Camera-primary mode:** `360px` default resizable right inspector (`--dock-w`) uses full-bleed hairline sections (zero nested card boxes). In `.is-cam-primary`, keep `.map-overlay`, dock, zoom, and status chip hidden in the `236px` map PiP so controls never overlap.
- **Z-index discipline:** Use only `--z-base` (`1`), `--z-hud` (`10`), `--z-chrome` (`20`), `--z-toast` (`40`), `--z-modal` (`50`).
- **Reuse existing modules under `webui/js/`** instead of reinventing chrome: `theme.js`, `notification_stack.js`, `events.js`, `progress_steps.js`, `working_pill.js`, `decision_inbox.js`, `command_card.js`, `empty_state.js`, `cmd_palette.js`, `shortcuts.js`, `motion_kit.js`. Keep styles centralized in `webui/style.css`.
- Prefer inline / progressive disclosure over modal-first flows.

#### E. Motion Engineering & Touch/Keyboard Parity
- **Frequency gate first:** Never animate keyboard-initiated or high-frequency repeated telemetry updates — motion must never make operator controls feel sluggish.
- **Budget & curve (`DESIGN.md` §4):** `120–160ms cubic-bezier(0.2, 0, 0, 1)` on color, background, border, or opacity, plus crisp `scale(0.98)` press feedback on buttons.
- **No `ease-in`, no `transition: all`, no bounce/spring, no layout-property animation** (`width`/`height`/`top`/`left`). Use CSS `transition` (not `@keyframes`) for rapidly retriggered UI so state changes interrupt and retarget smoothly.
- **Touch & hover hygiene:** Guard hover styles with `@media (hover: hover) and (pointer: fine)` where sticky touch hover would distract field operators. Hit targets: `>= 32×32px` desktop, `>= 38×38px` at `<= 1040px`, zero horizontal overflow down to `375px`.
- **Reduced motion:** Honor `@media (prefers-reduced-motion: reduce)` by disabling transforms/spinners and keeping transitions instant or minimal.

#### F. Honest States & Actionable Microcopy
- Never hide stale telemetry or server disconnect; empty and error states must name what failed and offer the smallest concrete recovery action.
- Use consistent action-specific Japanese verbs on buttons and toasts (never vague `"送信"` / `"エラーが発生しました"` / `"Something went wrong"`).
- Avoid middle dots (`·`) and em dashes (`—`) as metadata separators in new UI copy; drop redundant totals (`全 8 件` when already obvious) while keeping meaningful filter counts (`2 / 8`).

### 4. Edit Surgically
- Preserve API contracts, DOM IDs relied on by `test_webui_unit.mjs` / `audit_ui.py` / shortcuts, ROS routes, keyboard bindings (`Ctrl+K`, `Y`, etc.), and ARIA roles.
- Never silently introduce external libraries or rewrite unrelated modules.
- If adding a new token, z-index layer, or reusable primitive, update `DESIGN.md` in the same branch so design stays single-source.

### 5. Pre-Report Craft Audit (`PASS` / `REVISE` / `ESCALATE`)
Before finalizing, compare the changed UI from a neutral starting state against adjacent screens and score:
- **`PASS`**: All automated gates pass, zero unwaived P0/P1 slop tells, `E-STOP` dominance intact, both themes and `375px` mobile verified.
- **`REVISE`**: Any hard ban violated, `>= 2` checklist gaps, or critical interaction untested — fix before committing.
- **`ESCALATE`**: A requested change conflicts with `DESIGN.md`, `PRODUCT.md`, accessibility, or safety — flag explicitly to the user before overriding.

### 6. Mandatory Pre-Merge Verification Gate (`DESIGN.md` §5)

Run all three checks inside the worktree before committing/merging:

```bash
# 1. Static AI-slop scan (0 unwaived P0/P1 hits)
node .agents/skills/avoid-ai-design/scripts/detect.mjs ros/src/umeonigiri_webnav/webui/

# 2. Unit & NLU tests (must report fail 0)
node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs

# 3. Full headless visual & layout audit (must exit 0)
python3 ros/src/umeonigiri_webnav/test/audit_ui.py
```

`audit_ui.py` verifies `1440×900`, `1024×768`, `768×1024`, `390×844`, `375×812` × `light`/`dark`, `overflow=False`, `blur=0`, `tinyBtns=0`, `lowCR=0`, `err=0`, `Ctrl+K`, offline+20wp, `.is-cam-primary` PiP non-overlap, explicit theme toggle/reload/cycle, explicit light under OS dark, and `0` external network requests.

When reporting completion, state: (1) exact verdict (`PASS`/`REVISE`/`ESCALATE`) and verification command outputs, (2) concrete slop tells removed or intentionally waived via `DESIGN.md`, and (3) any unverified checks (e.g., if `node` or real hardware was unavailable) per `AGENTS.md` R10.
