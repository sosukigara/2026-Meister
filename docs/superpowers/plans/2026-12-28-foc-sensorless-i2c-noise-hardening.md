# foc_sensorless I2C ノイズ堅牢化 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** AS5600 の 20 cm I2C 通信で単発のデータ化け・NACK・タイムアウトを、ソフトウェアのみで検出・棄却・復旧・計測できるようにする。

**Architecture:** Arduino 非依存の純ロジック `sl_encoder_guard`（バイト検証・一致判定・角度差ゲート・残差ゲート・巻き戻し・AlphaBeta 速度）を新設し、native テストで検証する。`SlBoard` は I2C 読み（100 kHz、2-of-3 一致、バス復旧、カウンタ）だけを担当し、既存のオドメトリ計算を tracker に委譲する。

**Tech Stack:** C++17 (ESP32 Arduino / PlatformIO), Unity native test.

**Spec:** `docs/superpowers/specs/2026-12-28-foc-sensorless-i2c-noise-hardening-design.md`

## Global Constraints

- 変更は `firmware/foc_sensorless` のファームウェアのみ。ハードウェア・ROS 側は触らない。
- 定数は `include/sl_config.h` の 1 箇所に集約（R2）。Arduino 非依存コードに `sl_config.h` を include しない。
- `#AS5600` の既存トークンとテレメトリ CSV 形式は変えない（カウンタ `nack= corrupt= mismatch= jump= resid= rec=` を末尾に追記のみ）。
- すべての作業・ビルド・テスト・コミットは worktree `.worktrees/foc-sensorless-i2c-noise` 内で行う。
- 実機 20 cm ケーブルでの検証は `★要確認★`（未実施を明記）。

## Review Focus

- 角度 0/4095 の境界をまたぐ正常回転を誤棄却しないこと。
- raw 値のノイズ飛びで 1 回転分のオドメトリずれや速度スパイクを起こさないこと。
- I2C 失敗・不一致・外れ値が 3 tick 連続したら `as5600_ok=false`／速度 0 になり、復帰時に速度スパイクを出さないこと。
- `Wire` 再初期化中にミューテックスを二重取得してデッドロックしないこと。
- 既存の反転（`F`）・オドメトリリセット（`Z`）・`E` 出力が壊れないこと。

---

### Task 1: 設計書・実装計画

- [x] `docs/superpowers/specs/2026-12-28-foc-sensorless-i2c-noise-hardening-design.md` を作成
- [x] 本計画を作成

### Task 2: `sl_encoder_guard` の純ロジックと native テスト

**Files:**
- Create: `firmware/foc_sensorless/include/sl_encoder_guard.h`
- Create: `firmware/foc_sensorless/src/sl_encoder_guard.cpp`
- Modify: `firmware/foc_sensorless/platformio.ini` (`env:native` の `build_src_filter` に `+<sl_encoder_guard.cpp>`)
- Test: `firmware/foc_sensorless/test/test_state_machine/test_main.cpp`

**Interfaces:**
- `bool sl_ctrl::as5600BytesValid(uint8_t hi, uint8_t lo)`
- `int16_t sl_ctrl::as5600ShortestDeltaCounts(uint16_t from, uint16_t to)`
- `int sl_ctrl::findConsistentAngleSample(const uint16_t* samples, int count, int tolerance_counts)`
- `struct As5600TrackerConfig { float alpha, beta, max_counts_per_s, delta_slack_counts, residual_gate_rad; }`
- `struct As5600Sample { bool accepted, rejected_delta, rejected_residual; float angle_rad, velocity_rad_s; uint16_t raw; }`
- `class As5600Tracker`: `seed(raw, now_ms)`, `update(raw, now_ms)`, `reseed(raw, now_ms)`, `resetOdometry(now_ms)`, `setInvert(bool)`, `invert()`, `initialized()`, `rawCounts()`, `angleRad()`, `velocityRadS()`

- [x] **Step 1: 失敗するテストを書く**
  - バイト検証: `hi=0x0F` OK / `hi=0x10` NG
  - 最短差分: `4095->0 = +1`, `0->4095 = -1`, `100->3956 = -240`
  - 一致判定: 完全一致・±4 counts 一致・3 サンプル中 2 個一致・不一致なし
  - 正常回転（0/4095 境界含む）で角度が累積する
  - ノイズ飛び（例: 100 -> 3956 を 10 ms）が棄却され、累積角度・速度が変わらない
  - 残差ゲート: 差分ゲートは通るが予測から 0.10 rad 超ズレるサンプルを棄却
  - 0.6 wheel rps 相当へのステップで正常サンプルを連続採用する
  - `reseed` でゲート迂回・速度 0・角度更新
  - 反転・オドメトリリセット
- [x] **Step 2: `pio test -e native` で失敗を確認（未定義シンボル）**
- [x] **Step 3: `sl_encoder_guard` を実装し、native ビルド対象に追加**
- [x] **Step 4: `pio test -e native` ですべて PASS**
- [ ] **Step 5: コミット**

（レビュー後修正: `clearVelocity`、残差予測の正確角度基準、bootstrap 速度再獲得（反転符号含む）、共有 DT clamp、tick 単位バス失敗・復旧、非バス失敗での連続バス失敗リセット、fast-mode 遅延復元と CONF 2 回一致検証、`mismatch` 分離、テスト追加）

### Task 3: `SlBoard` 統合（100 kHz・2-of-3・バス復旧・カウンタ）

**Files:**
- Modify: `firmware/foc_sensorless/include/sl_config.h`
- Modify: `firmware/foc_sensorless/include/sl_board.h`
- Modify: `firmware/foc_sensorless/src/sl_board.cpp`
- Modify: `firmware/foc_sensorless/src/sl_drive.cpp` (`printEncoderStatus`)

- [x] 設定定数追加（`kI2cClockHz=100000`、読み回数・一致幅・ゲート・復旧・統計）
- [x] `SlBoard`: `As5600Tracker` へ委譲、`readRawAngleConsistentLocked`、`recoverI2cBusLocked`、`As5600Stats` とアトミックカウンタ
- [x] `setAs5600FastModeLocked` を分離して復旧時にデッドロックしない
- [x] `printEncoderStatus` に `nack= corrupt= mismatch= jump= resid= rec=` を追記
- [x] **ビルド検証**: 全 10 環境 `pio run -e openloop_m0 ... -e sensorless_rear` 成功
- [x] **テスト**: `pio test -e native` 53/53 PASS
- [ ] コミット

### Task 4: ドキュメント更新とレビュー

**Files:**
- Modify: `firmware/foc_sensorless/README.md`
- Modify: `docs/superpowers/README.md`
- [x] README に I2C 堅牢化の設定とカウンタの読み方を追記（`★要確認★` 明記）
- [x] `docs/superpowers/README.md` に本 spec/plan を追記
- [ ] `git diff main...HEAD` をレビュー（サブエージェントレビュー＋自己確認）
- [ ] レビュー指摘を修正し、再テスト・再ビルド
- [ ] main に `--no-ff` マージして push、worktree を削除
