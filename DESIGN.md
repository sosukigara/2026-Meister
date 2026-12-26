---
version: 4.0
name: Meister
description: Apple Human Interface Guidelines (Liquid Glass・システム連動ライト/ダーク) に準拠した自律移動ロボット運行コンソール。
reference: https://developer.apple.com/design/human-interface-guidelines/
colors:
  dark:
    bg: "#000000"
    chrome: "rgba(28, 28, 30, 0.78)"
    surface: "#1c1c1e"
    surface2: "#2c2c2e"
    surface3: "#3a3a3c"
    line: "rgba(84, 84, 88, 0.65)"
    lineStrong: "rgba(255, 255, 255, 0.16)"
    ink: "rgba(255, 255, 255, 0.96)"
    ink2: "rgba(235, 235, 245, 0.68)"
    ink3: "rgba(235, 235, 245, 0.44)"
    accent: "#0a84ff"
    cyan: "#64d2ff"
    green: "#30d158"
    amber: "#ff9f0a"
    red: "#ff453a"
  light:
    bg: "#f2f2f7"
    chrome: "rgba(249, 249, 251, 0.80)"
    surface: "#ffffff"
    surface2: "#f2f2f7"
    surface3: "#e5e5ea"
    line: "rgba(60, 60, 67, 0.18)"
    lineStrong: "rgba(60, 60, 67, 0.29)"
    ink: "rgba(0, 0, 0, 0.90)"
    ink2: "rgba(60, 60, 67, 0.72)"
    ink3: "rgba(60, 60, 67, 0.48)"
    accent: "#007aff"
    cyan: "#0071a4"
    green: "#248a3d"
    amber: "#c93400"
    red: "#d70015"
typography:
  sans: '-apple-system, BlinkMacSystemFont, "SF Pro Text", "SF Pro Display", "Hiragino Sans", "Hiragino Kaku Gothic ProN", "Noto Sans JP", system-ui, sans-serif'
  mono: 'ui-monospace, "SF Mono", SFMono-Regular, Menlo, Monaco, monospace'
rounded:
  xs: 6px
  sm: 8px
  md: 12px
  lg: 16px
  pill: 9999px
---

# Meister Design System v4 — Apple Human Interface Guidelines

Apple の [Human Interface Guidelines (HIG)](https://developer.apple.com/design/human-interface-guidelines/) に準拠した、自律移動ロボット運行コンソールのデザインシステム仕様。

## 1. 設計思想

- **コンテンツ優先（Deference & Clarity）**: 2D マップビューポートとライブ認識カメラを主役とし、ツールバーやインスペクタは操作を妨げない明快な階層に収める。
- **Liquid Glass マテリアル（Depth）**: トップコマンドバー、ボトムステータスバー、マップ上の座標オーバーレイ、ビジョンデバッグ HUD、モーダルシート、トーストに半透明ガラス面（`backdrop-filter: blur(24px) saturate(180%)`）と繊細なスペキュラ境界線を適用し、コンテンツ層と操作層を視覚的に分離する。
- **システム連動のライト / ダーク外観（Adaptive Appearance）**: Apple HIG の Dark Mode 指針に従い、アプリ独自のテーマ切替は設けず OS の `prefers-color-scheme` に自動追従する。OccupancyGrid マップも外観切替に合わせて自動再着色する。
- **同心円角丸とネイティブ操作部品**: カプセル型プライマリボタン・トグルスイッチ・インセット型セグメントコントロール・グループ化カードを採用し、直感的で一貫した操作感を提供する。
- **アクセシビリティ準拠**:
  - WCAG AA（4.5:1 以上）のコントラスト比をライト・ダーク双方で確保。
  - 色だけに頼らない状態表現（形状・ラベル・アイコン併用）。
  - `prefers-contrast: more`（コントラストを上げる）、`prefers-reduced-transparency: reduce`（透明度を下げる）、`prefers-reduced-motion: reduce`（視差効果を減らす）、`@media (pointer: coarse)`（タッチ端末向け 44pt ターゲット）に完全対応。

## 2. カラーシステム（Apple System Colors）

| トークン | Dark Mode | Light Mode | 役割 |
| :--- | :--- | :--- | :--- |
| `--bg` | `#000000` | `#f2f2f7` | キャンバス背景・グループ基底面 |
| `--chrome` | `rgba(28,28,30,0.78)` | `rgba(249,249,251,0.80)` | Liquid Glass ツールバー・ステータスバー |
| `--surface` | `#1c1c1e` | `#ffffff` | パネル面・グループカード地 |
| `--surface-2` | `#2c2c2e` | `#f2f2f7` | 二次面・インセットコントロール地 |
| `--surface-3` | `#3a3a3c` | `#e5e5ea` | ホバー・選択・入力強調面 |
| `--ink` | `rgba(255,255,255,0.96)` | `rgba(0,0,0,0.90)` | Primary Label |
| `--ink-2` | `rgba(235,235,245,0.68)` | `rgba(60,60,67,0.72)` | Secondary Label |
| `--ink-3` | `rgba(235,235,245,0.44)` | `rgba(60,60,67,0.48)` | Tertiary Label |
| `--accent` | `#0a84ff` | `#007aff` | System Blue（主操作・選択・フォーカス） |
| `--cyan` | `#64d2ff` | `#0071a4` | System Cyan/Teal（機体位置・軌跡・稼働） |
| `--green` | `#30d158` | `#248a3d` | System Green（通過済み・正常・トグル ON） |
| `--amber` | `#ff9f0a` | `#c93400` | System Orange（再開目標・一時停止・警告） |
| `--red` | `#ff453a` | `#d70015` | System Red（停止・E-STOP・録画・異常） |

## 3. タイポグラフィ

- **Sans**: San Francisco (`-apple-system`, `SF Pro Text` / `SF Pro Display`) + ヒラギノ角ゴ / Noto Sans JP。
- **Mono**: `SF Mono` (`ui-monospace`)。数値テレメトリ・座標・タイムスタンプには `font-variant-numeric: tabular-nums` を適用。
- **ウェイト**: 視認性維持のため Ultralight / Thin / Light は禁止し、Regular (400) / Medium (500) / Semibold (600) / Bold (700) を使用する。

## 4. 空間レイアウト（100dvh 固定・ドッキング構成）

```text
+------------------------------------------------------------------------------+
| [Meister][SLAM][地図保存]   [全面探索] (走行開始) [停止] [E-STOP]   [録画][設定] | 56px Liquid Glass Bar
+-----------------------------------------------------------+------------------+
| [2D マップ · 更新時刻 · 地図サイズ]   [追従][格子][移動][+][-][全体] | [カメラ][状態][展開][ON/OFF] |
|                                                           | 16:9 ライブ映像    |
|               外観連動 2D マップビューポート                  | FPS / 解像度 / 検出 |
|          (1m格子・原点軸・6輪機体・軌跡・経路・スケール)       +------------------+
|                                                           | (経路|手動|アーム|指令|ログ) |
| (CURSOR · 機体距離 · 100%)                                  | インスペクタドック  |
+-----------------------------------------------------------+------------------+
| [3px 進捗バー] NAV · POSE · VEL · ARM · CAM          Enter 走行 · Esc 停止 · ? | 34px Liquid Glass Status
+------------------------------------------------------------------------------+
```
