# Superpowers Specs & Implementation Plans (`docs/superpowers/`)

個別機能の短期設計書（`specs/`）および実装計画（`plans/`）のアーカイブです。

## 設計書（Specs）

| ファイル | 対象 |
|---|---|
| [specs/2026-11-28-m5stack-imu-design.md](specs/2026-11-28-m5stack-imu-design.md) | M5Stack Tab5 IMU ファームウェア設計（BMI270 → `0xA5 0x84` 22B フレーム） |
| [specs/2026-11-30-voice-detailed-data-design.md](specs/2026-11-30-voice-detailed-data-design.md) | 音声認識ツール（`tools/voice_cmd_proto`）の詳細データ表示設計 |
| [specs/2026-12-28-foc-sensorless-i2c-noise-hardening-design.md](specs/2026-12-28-foc-sensorless-i2c-noise-hardening-design.md) | `foc_sensorless` AS5600 I2C ノイズ堅牢化（約20 cmケーブル・ソフトウェアのみ）設計 |

## 実装計画（Plans）

| ファイル | 対象 |
|---|---|
| [plans/2027-01-01-comm-autonomy-math-bugfix-plan.md](plans/2027-01-01-comm-autonomy-math-bugfix-plan.md) | **通信・自動走行アルゴリズム・計算 バグ修正計画**（Phase 1–5 分割・一次ソース監査結果と検証計画） |
| [plans/2026-12-22-autonomy-100x-precision-1pct-load/00-MASTER-PLAN.md](plans/2026-12-22-autonomy-100x-precision-1pct-load/00-MASTER-PLAN.md) | **Meister 自動走行 精度100倍・負荷1/100 マスター実行計画書**（他 AI ハンドオフ仕様・精度/負荷 4 ファイル構成） |
| [plans/2026-12-21-quality-100x/00-MASTER-PLAN.md](plans/2026-12-21-quality-100x/00-MASTER-PLAN.md) | **Meister 2026 品質100倍化 マスター実行計画書**（親計画＋Track 1–4 分割計画） |
| [plans/2026-11-28-m5stack-imu.md](plans/2026-11-28-m5stack-imu.md) | M5Stack Tab5 IMU ファームウェア実装計画 |
| [plans/2026-11-30-voice-detailed-data.md](plans/2026-11-30-voice-detailed-data.md) | 音声認識ツールの詳細データ表示 実装計画 |
| [plans/2026-12-28-foc-sensorless-i2c-noise-hardening.md](plans/2026-12-28-foc-sensorless-i2c-noise-hardening.md) | `foc_sensorless` AS5600 I2C ノイズ堅牢化 実装計画 |
