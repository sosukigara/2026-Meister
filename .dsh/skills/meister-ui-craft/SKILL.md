---
name: meister-ui-craft
description: Design, build, audit, and polish the Meister 2026 Web UI (`ros/src/umeonigiri_webnav/webui/`) with zero AI slop and strict alignment to `DESIGN.md` and `PRODUCT.md`. Use whenever creating, editing, refactoring, or reviewing any HTML, CSS, JS, or Canvas/WebGL UI under `umeonigiri_webnav/webui/`. Pairs the vendored `avoid-ai-design` scanner with Meister's Warm Swiss Grid × Field Telemetry Console rules, Japanese typesetting, offline-first ES module constraints, primitive reuse, and Playwright verification gate.
license: MIT
compatibility: Works in any agent that reads agentskills.io SKILL.md files (dsh, OpenCode, Pi, Claude Code, Codex CLI, Cursor). Requires Node 18+ for unit tests and `avoid-ai-design/scripts/detect.mjs`, and Python 3 + Playwright for `audit_ui.py`.
metadata:
  author: 2026-Meister
  version: "1.0.0"
  tags: ui design anti-slop webui robotics swiss-grid japanese
  agentskills_spec: "1.0"
---

# Meister UI Craft — Anti-Slop & Design-System Execution

Build and refine `ros/src/umeonigiri_webnav/webui/` so every screen feels deliberately engineered for field robotics operators — never like an AI-generated dashboard template.

This skill is the **single operational guide** for UI work in `2026-Meister`. It never replaces the contracts it points to:
- **Visual contract:** `DESIGN.md` (color tokens, typography, motion, primitives, verification gate)
- **Product contract:** `PRODUCT.md` (operator task priority, E-STOP dominance, honest status)
- **Repo rules:** `AGENTS.md` (especially R1 file splitting, R2 single source of truth, R13 worktree-only edits)
- **Generic slop scanner:** `.dsh/skills/avoid-ai-design/` (`scripts/detect.mjs` + `references/ai-tells-catalog.md`)

> Treat `DESIGN.md` and `PRODUCT.md` as authoritative. If a generic anti-slop rule conflicts with `DESIGN.md` (e.g., Warm Swiss Grid intentionally uses warm paper tones or mono telemetry labels), **`DESIGN.md` wins**.

## Workflow

Execute in this order. Do not skip steps 1, 2, or 5.

### 1. Scope & Read Real Files
- Edit inside a git worktree (`.worktrees/<topic>`, `AGENTS.md` R13). Never edit `main` directly.
- Read the exact files in scope under `ros/src/umeonigiri_webnav/webui/` (`index.html`, `style.css`, and relevant `js/*.js` modules) plus `DESIGN.md` §2–§4.1 before proposing or writing code.
- Identify which **operator task** from `PRODUCT.md` the change serves (1. `E-STOP` safety `< 1 s`, 2. situational awareness `< 2 s`, 3. mission control, 4. field debugging).

### 2. Baseline AI-Slop Scan
Run the vendored zero-dependency scanner on the files in scope:

```bash
node .dsh/skills/avoid-ai-design/scripts/detect.mjs ros/src/umeonigiri_webnav/webui/
```

For targeted audits, pass specific files (`index.html`, `style.css`, `js/<file>.js`). Keep in mind the scanner catches code-certain tells only; visual hierarchy, rhythm, and Japanese line breaks must be checked visually in step 5.

### 3. Design & Architecture Checklist (Before Editing)

Check every change against these hard rules:

#### A. Hard Bans (Zero Tolerance)
- **No decorative slop:** `box-shadow`, `backdrop-filter`, decorative gradients, `border-radius > 0`, pill soup, glowing borders, neon accents, or floating rounded cards.
- **No bouncy/scale motion:** No `scale()`, spring, or bounce hover/active animations. Transitions are `120–160ms cubic-bezier(0.2, 0, 0, 1)` on color, border, or background only. Always honor `@media (prefers-reduced-motion: reduce)`.
- **No external runtime dependencies:** Zero Google Fonts CDNs, zero third-party scripts, zero npm/bundler steps. Everything runs offline as buildless Vanilla ES Modules on Orange Pi 5 Max.
- **No unrequested emojis or decorative badges:** No waving emojis, "PRO"/"New" chips, decorative `01/02/03` numbering, icon-in-a-rounded-square placeholders, or arrow glyphs stapled to routine buttons.
- **No second-order default drift:** Do not sneak in cream-with-terracotta, near-black-with-acid-green, slate-blue SaaS palettes, or random hex literals that bypass `--sw-*` tokens.

#### B. Color, Contrast & Theme Parity
- Use `--sw-*` tokens from `DESIGN.md` §2 only. Never hardcode hex values when a token exists.
- Reserve `--sw-vermilion` (`#c82e22` light / `#ff6e5e` dark) strictly for active state, keyboard focus, and danger. `E-STOP` (`.btn-estop`) keeps high-contrast `#b8261a` bg with `#faf9f5` text.
- Maintain **WCAG AA >= 4.5:1** contrast in both light and dark modes.
- Every color change must respect explicit theme selection managed by `js/theme.js` (`:root[data-theme="light"]` / dark base tokens + `@media (prefers-color-scheme: light)` fallback). If touching 2D/3D canvas rendering, keep `js/map_view.js` LUT and `js/arm_view3d.js` materials subscribed to `meister:themechange`.

#### C. Typography & Japanese Typesetting (`lang="ja"`)
- Sans: `"DM Sans", "Noto Sans JP", "Noto Sans CJK JP", "Hiragino Sans", sans-serif`
- Mono: `"Noto Mono", ui-monospace, "SF Mono", "DejaVu Sans Mono", Menlo, monospace`
- Minimum sizes: `11.5px` for labels/keys, `11px` for numeric badges only. Never `< 11px`.
- Descriptive Japanese prose (empty states, help text, toasts): `line-height: 1.65`. Chrome/headings: `1.2–1.35`.
- Japanese headings, panel/dialog titles, tab labels: `font-feature-settings: "palt"`.
- Natural wrapping: `word-break: auto-phrase` for prose; `overflow-wrap: anywhere` for long ROS topic/parameter names (avoid `word-break: break-all`).
- Live telemetry, coordinates, distances, and timers: always `font-variant-numeric: tabular-nums`.

#### D. Reuse Existing Primitives (Do Not Reinvent)
Before writing new UI chrome, reuse the existing modules under `ros/src/umeonigiri_webnav/webui/js/`:
- `theme.js` — explicit `system` / `light` / `dark` state machine (`#btn-theme`, `Y`, command palette)
- `notification_stack.js` / `events.js` — max-3 hover/focus-pausable notifications & undoable actions
- `progress_steps.js` — accessible `role="progressbar"` pipeline steps
- `working_pill.js` — `data-state` spinner/check pill with elapsed time
- `decision_inbox.js` — explicit two-button candidate decisions with `role="status"` confirmation
- `command_card.js` — expandable parsed JSON cards, retry only for failed entries
- `empty_state.js` — consistent icon tile + title + optional text/action empty states
- `cmd_palette.js` / `shortcuts.js` — keyboard parity (`Ctrl+K` / single-key shortcuts)

Styles stay centralized in `webui/style.css`. Keep `.inspector-dock`, `.deck-panel`, and `.cam-panel` responsive via `@container (max-width: 360px)` wrapping — never hide or disable controls at narrow widths.

#### E. Safety, Honesty & Hit Targets
- `E-STOP` stays reachable and visually dominant in every state and viewport (`1440×900` down to `375×812`).
- Never hide stale telemetry or server disconnect; show explicit recovery actions in empty/error states.
- Hit targets: `>= 32×32px` on desktop, `>= 38×38px` at `@media (max-width: 1040px)`.
- Focus ring: `2px solid var(--sw-vermilion)` with `2px` offset on `:focus-visible`.

### 4. Edit Surgically
- Preserve existing API contracts, DOM IDs relied on by tests/shortcuts, ROS routes, keyboard bindings, and accessibility roles (`aria-*`, `role="status"`, `role="progressbar"`).
- Do not add silent dependencies or rewrite working modules unrelated to the task.
- If a microcopy label is generic or vague ("Submit", "Something went wrong", "Elevate"), sharpen it to name the exact robot action or failure recovery in concise, natural Japanese (or matching repo terminology like `E-STOP`, `ROS`, `Nav2`).
- If adding a new reusable primitive or design token, document it in `DESIGN.md` in the same branch so design stays single-source.

### 5. Mandatory Pre-Merge Verification Gate

Run all three checks inside the worktree before committing/merging:

```bash
# 1. Re-scan for AI slop (target: 0 unapproved P0/P1 hits)
node .dsh/skills/avoid-ai-design/scripts/detect.mjs ros/src/umeonigiri_webnav/webui/

# 2. Unit & NLU tests (must report fail 0)
node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs

# 3. Full headless visual & layout audit (must exit 0)
python3 ros/src/umeonigiri_webnav/test/audit_ui.py
```

`audit_ui.py` covers `1440×900`, `1024×768`, `768×1024`, `390×844`, and `375×812` in both `light` and `dark`, plus `Ctrl+K`, offline banner, 20-waypoint stress, explicit theme toggle/reload/cycle, explicit light under OS dark, and `0` external network requests.

When reporting completion, clearly state:
1. Which checks passed with exact results (`fail 0`, exit `0`, scanner summary).
2. What visual/slop issues were removed or intentionally kept (with `DESIGN.md` justification).
3. Any unverified behavior (e.g., real-hardware telemetry or touch device checks) per `AGENTS.md` R10.
