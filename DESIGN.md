# Meister Design System v5 — Google Material Design 3 × Anti-Slop

Meister 2026 Web UI (`ros/src/umeonigiri_webnav/webui/`) follows **Google Material Design 3** (`https://m3.material.io/styles`) combined with **Anti-Slop engineering UI principles** (purposeful information architecture, zero decorative clutter, uniform geometric SVG iconography, and low-travel operational ergonomics).

## 1. Layout Architecture (Canonical Supporting Pane + Navigation Rail)

- **Left Navigation Rail (`80px`)**: Separates the 5 operational phases (`自律`, `手動`, `アーム`, `指令`, `ログ`) using M3 `56×32px` active pill indicators (`--m3-secondary-container`), with diagnostic/configuration dialogs (`認識`, `地図`, `設定`, `ヘルプ`) anchored at the bottom.
- **Focused Top App Bar (`58px`)**: Shows only brand identity + active mode tag, a calm tabular-monospace telemetry strip (`NAV / POSE / VEL / ARM / CAM`), ROSBAG recording toggle, and a physically isolated `E-STOP` button.
- **Primary Spatial Canvas (Left, `24px` rounded card)**: Full-height 2D OccupancyGrid SLAM map with floating M3 HUD pills:
  - Top-left: Layer toggles (`追従 / 格子 / 移動 / 軌跡消去`) + map reception status.
  - Top-right: Cursor coordinates & zoom readout.
  - Bottom-center: **Mission Action Dock** (`走行開始 / 全面探索 / 停止 / 地図名 + 地図保存`) placed directly over the map to minimize eye and pointer travel.
  - Bottom-right: Zoom (`+ / − / 全体`) pill.
- **Supporting Context Pane (Right, `412px`, `24px` rounded cards)**:
  - Top card: Eye-in-hand Vision Camera with 1-click **Stage Swap** (`主画面入替`, toggling `.is-cam-primary` to promote the camera to the primary left pane), expand dialog, streaming switch, and collapse toggle.
  - Bottom card: Active phase inspector switched by the Navigation Rail (eliminating redundant in-card tab bars).

## 2. Color System (M3 Tonal Surface Stepping)

- **Adaptive Light & Dark** via `prefers-color-scheme`, using tonal surface stepping (`surface-container` → `surface-low` → `surface-lowest` → `surface-high`) instead of nested hairline boxes:
  - **Dark (default)**: `#10141c` container, `#131821` rail, `#171d27` primary panes, `#a8c7fa` primary, `#1b355e` tonal container, `#dc2626` E-STOP.
  - **Light**: `#eaeff7` container, `#f4f6fa` rail, `#ffffff` primary panes, `#0b57d0` primary, `#d3e3fd` tonal container, `#ba1a1a` E-STOP.
- `js/map_view.js` dynamically rethemes OccupancyGrid pixels via a 256-entry LUT to match M3 Light (`#f4f6fa` / `#ffffff`) and M3 Dark (`#11151c` / `#181e29`).

## 3. Typography, Iconography & Motion

- **Typography**: `Inter` / `Noto Sans JP` UI sans + `tabular-nums` monospace for all live telemetry, coordinates, FPS, and waypoint distances.
- **Iconography**: Uniform `1.8px`-stroke geometric SVG icons only (no emoji UI icons or decorative sparkles).
- **Motion & Accessibility**: M3 Emphasized easing (`cubic-bezier(0.2, 0, 0, 1)`), full keyboard navigation (`1–5`, `Enter`, `Esc`, `S`, `T`, `G`, `F`, `D`, `R`, `P`, `?`), `prefers-reduced-motion: reduce`, `prefers-contrast: more`, and responsive rail collapse below `1040px`.
