# Superpowers Specs & Implementation Plans (`docs/superpowers/`)

個別機能の短期設計書（`specs/`）と実装計画（`plans/`）のアーカイブです。当時の設計判断・監査結果・手順を保存するためのものであり、**現行のルール・規約の唯一の定義源はリポジトリ直下の [AGENTS.md](../../AGENTS.md)** です。本ディレクトリ内の計画書に記載されたルール・worktree 手順・判定語彙・物理値は歴史的記録として扱い、最新の規約は必ず `AGENTS.md` と現行ソースを確認してください。

## レイアウト

- `specs/` — 短期設計書（`YYYY-MM-DD-<topic>-design.md`）。日付は設計・決定の日付。
- `plans/` — 実装計画書（`YYYY-MM-DD-<topic>.md`、または `YYYY-MM-DD-<topic>/` 配下の複数ファイル構成）。日付は作成・監査の日付。

## 設計書（Specs）

新しい順。

| ファイル | 日付 | 対象 | 概要/位置づけ |
|---|---|---|---|
| [specs/2026-12-28-foc-sensorless-i2c-noise-hardening-design.md](specs/2026-12-28-foc-sensorless-i2c-noise-hardening-design.md) | 2026-12-28 | `firmware/foc_sensorless` | AS5600 約 20 cm I2C 通信のノイズ堅牢化設計（制御側ファームウェアのみ、基板・プルアップ変更なし）。 |
| [specs/2026-12-09-vision-bottleneck-optimization-design.md](specs/2026-12-09-vision-bottleneck-optimization-design.md) | 2026-12-09 | `umeonigiri_vision`, `umeonigiri_moveit_config` | 視覚パイプラインのボトルネック最適化とクラス非依存の頭上把持検出（追加学習なしで未知物体を扱う設計）。 |
| [specs/2026-11-30-voice-detailed-data-design.md](specs/2026-11-30-voice-detailed-data-design.md) | 2026-11-30 | `tools/voice_cmd_proto` | 音声認識ツールの「詳細データ」パネル追加に関する短期設計。 |
| [specs/2026-11-28-m5stack-imu-design.md](specs/2026-11-28-m5stack-imu-design.md) | 2026-11-28 | `firmware/m5stack_imu` | M5Stack Tab5 内蔵 BMI270 6 軸 IMU の読み出し・USB シリアル送信・Tab5 画面表示の設計。 |

## 実装計画（Plans）

新しい順。複数ファイル構成の計画はメインの `00-MASTER-PLAN.md` をリンクし、構成ファイルを備考に列挙します。

| ファイル | 日付 | 対象 | 概要/位置づけ |
|---|---|---|---|
| [plans/2027-01-01-webnav-launch-ci-bugfix-plan.md](plans/2027-01-01-webnav-launch-ci-bugfix-plan.md) | 2027-01-01 | `umeonigiri_webnav`, launch, serial bridge, CI | Webnav・Launch・Bridge・CI 品質ゲート・リポジトリ衛生の残存バグ修正計画。`2027-01-01-comm-autonomy-math-bugfix-plan.md` マージ後の残存課題を扱う。 |
| [plans/2027-01-01-comm-autonomy-math-bugfix-plan.md](plans/2027-01-01-comm-autonomy-math-bugfix-plan.md) | 2027-01-01 | 通信層・自動走行アルゴリズム・計算 | 静的コード監査（4 領域並列）に基づく通信・自動走行・数値計算のバグ修正計画（Phase 1–5）。 |
| [plans/2026-12-28-foc-sensorless-i2c-noise-hardening.md](plans/2026-12-28-foc-sensorless-i2c-noise-hardening.md) | 2026-12-28 | `firmware/foc_sensorless` | AS5600 I2C ノイズ堅牢化の実装計画（`sl_encoder_guard` 新設と native テスト）。 |
| [plans/2026-12-25-real-hardware-bringup-fix-plan.md](plans/2026-12-25-real-hardware-bringup-fix-plan.md) | 2026-12-25 | 全系（実機投入前） | 5 領域並列の静的コード監査に基づく実機投入前バグ修正計画。着手前の決定事項と領域別修正項目を整理。 |
| [plans/2026-12-22-autonomy-100x-precision-1pct-load/00-MASTER-PLAN.md](plans/2026-12-22-autonomy-100x-precision-1pct-load/00-MASTER-PLAN.md) | 2026-12-22 | `umeonigiri_autonomy`, `umeonigiri_serial_bridge`, `umeonigiri_lidar`, `umeonigiri_webnav` | 自動走行の精度 100 倍・負荷 1/100 化の親計画。構成: [01-PRECISION-100X.md](plans/2026-12-22-autonomy-100x-precision-1pct-load/01-PRECISION-100X.md)（精度）, [02-LOAD-1PCT.md](plans/2026-12-22-autonomy-100x-precision-1pct-load/02-LOAD-1PCT.md)（負荷）, [03-AI-HANDOFF-PROTOCOL.md](plans/2026-12-22-autonomy-100x-precision-1pct-load/03-AI-HANDOFF-PROTOCOL.md)（他 AI 向けハンドオフ手順）。 |
| [plans/2026-12-22-launch-audit-fix-plan.md](plans/2026-12-22-launch-audit-fix-plan.md) | 2026-12-22 | `./launch`（sim・実機配線モード） | `./launch` の実測監査で検出した障害・課題の根本原因整理と修正手順書。 |
| [plans/2026-12-21-quality-100x/00-MASTER-PLAN.md](plans/2026-12-21-quality-100x/00-MASTER-PLAN.md) | 2026-12-21 | 全系（自動走行 / FOC / main_board / 周辺・CI） | 品質 100 倍化の親計画。構成: [01-TRACK-AUTONOMY.md](plans/2026-12-21-quality-100x/01-TRACK-AUTONOMY.md)（Track 1 自動走行）, [02-TRACK-FOC-SENSORLESS.md](plans/2026-12-21-quality-100x/02-TRACK-FOC-SENSORLESS.md)（Track 2 FOC）, [03-TRACK-MAIN-BOARD.md](plans/2026-12-21-quality-100x/03-TRACK-MAIN-BOARD.md)（Track 3 main_board）, [04-TRACK-ECOSYSTEM.md](plans/2026-12-21-quality-100x/04-TRACK-ECOSYSTEM.md)（Track 4 周辺・統合 CI）。 |
| [plans/2026-11-30-voice-detailed-data.md](plans/2026-11-30-voice-detailed-data.md) | 2026-11-30 | `tools/voice_cmd_proto` | 音声認識ツールの詳細データ表示 実装計画（`js/metrics.js` 分割・Node テスト）。 |
| [plans/2026-11-28-m5stack-imu.md](plans/2026-11-28-m5stack-imu.md) | 2026-11-28 | `firmware/m5stack_imu` | M5Stack Tab5 IMU ファームウェア実装計画（BMI270 読み出し・USB シリアル送信・画面表示）。 |
