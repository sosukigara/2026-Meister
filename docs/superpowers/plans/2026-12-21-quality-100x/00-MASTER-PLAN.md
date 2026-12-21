# Meister 2026 — 品質100倍化 マスター実行計画書（実装仕様級）

> **対象リポジトリ**: `sosukigara/2026-Meister`（ベースコミット: `0ac9db7`, 2026-12-21）
> **用途**: 他のAIエージェント／並列開発セッションへそのまま渡し、設計迷い・推測実装・回帰バグなしでエンドツーエンド実行させるための親マスター計画書。
> **最優先ゴール**: **実機本番の完成度**（走破性・追従精度・安全性・電力効率・Sim→実機一致）を別次元に引き上げつつ、保守不能な巨大ファイル（R1違反）・未計測ギャップ（R4）・プロトコル制約・自動評価の不在を根絶する。

---

## 1. 計画書マップ（1親＋4トラック分割構成）

各トラックファイルは「関数レベルの分割マップ」「バイト単位のプロトコル仕様」「数式・制御則」「単体/結合/異常注入テストマトリクス」「実機ゲート」まで自己完結で記述している。

| ファイル | 担当領域 | 主対象パス | 優先度 |
| :--- | :--- | :--- | :---: |
| **本書 (`00-MASTER-PLAN.md`)** | 全体アーキテクチャ・定量KPI・依存グラフ・リスク管理・共通規約・AI引継ぎプロンプト | リポジトリ全体 | 必読 |
| [01-TRACK-AUTONOMY.md](01-TRACK-AUTONOMY.md) | 自動走行（自動回帰ベンチ基盤・実機6輪Odom統合・追従精度＆ステア遅れ補償・動的回避＆高速探索） | `ros/src/umeonigiri_autonomy/`, `umeonigiri_serial_bridge`(odom), `umeonigiri_lidar/` | P0 |
| [02-TRACK-FOC-SENSORLESS.md](02-TRACK-FOC-SENSORLESS.md) | センサレスFOC駆動（`sl_drive.cpp`分割・デュアル電源＆I²t安全・Active-Flux+MTPA+無衝撃Plan B縮退・460800 bpsバイナリCRC刷新） | `firmware/foc_sensorless/`, `umeonigiri_serial_bridge`(`foc_bridge_*`), `tools/foc_spin_test.py` | P0 |
| [03-TRACK-MAIN-BOARD.md](03-TRACK-MAIN-BOARD.md) | メインボード制御（`0xA5 0x5A` v2一括刷新・STS3235バーストリード全8軸ヘルス・全系50 ms以内連動E-STOP） | `firmware/main_board/`, `ros/config/meister_robot.yaml`, `tools/gen_config.py`, `umeonigiri_serial_bridge/` | P0 |
| [04-TRACK-ECOSYSTEM.md](04-TRACK-ECOSYSTEM.md) | 周辺底上げ＆統合CI（Web UI地図永続化P21解消・HWヘルス/E-STOP表示・Vision/Arm巨大ファイル分割・ワンコマンド品質ゲート） | `umeonigiri_webnav/`, `umeonigiri_vision/`, `umeonigiri_moveit_config/`, `tools/` | P1 |

---

## 2. 目標システム全体アーキテクチャ（刷新後）

```mermaid
flowchart TB
  subgraph PC["Orange Pi 5 Max / PC (Ubuntu 24.04 / ROS 2 Jazzy)"]
    subgraph CONT["nav2_container (component_container_mt, A76: 4-7 / A55: 0-3)"]
      NAV["Nav2 + ShortestSmoothPlanner (分割済)<br/>+ ExactPathTracker (ステア遅れ/dk/ds補償)"]
      SLAM["SLAM Toolbox / AMCL"]
      LIDAR["d500_node (3Dチルト+SE2デスキュー)"]
      SB["umeonigiri_serial_bridge (0xA5 0x5A v2)<br/>+ 6輪AS5600/IMU 3D斜面オドメトリ"]
      IB["umeonigiri_imu_bridge (M5Stack BMI270)"]
      SUP["SafetySupervisor (全系E-STOP調停 < 50ms)<br/>/system/estop_state, /diagnostics"]
      SUSP["active_suspension_controller"]
      GRASP["auto_grasp_node (分割済, 実機フェイルクローズ)"]
      VIS["yolo_grasp (RKNN NPU 3ワーカー + V4L2ロック)"]
      WEB["umeonigiri_webnav (:8088, 永続地図 + HW/ESTOP UI)"]
    end
    FB["umeonigiri_foc_bridge (460800 bps バイナリCRC)<br/>/foc/wheel_states (100Hz), /foc/health"]
  end

  subgraph HW["実機ハードウェア (3S LiPo直結 / ベンチ12V 6A切替)"]
    MAIN["firmware/main_board (ESP32)<br/>0xA5 0x5A v2 @ 115200<br/>STS3235 8軸バーストリード + Rocker/J2 PWM<br/>+ HW E-STOP拡張入力"]
    FOC["firmware/foc_sensorless x3 (MKS ESP32 FOC V2.0)<br/>FRONT / MID / REAR (M0+M1 2ch同時)<br/>Active-Flux Ortega + MTPA + 無衝撃Plan B縮退<br/>0xAA 0x55 バイナリCRC @ 460800 + I²t/VIN/OVP保護"]
    M5["firmware/m5stack_imu (M5Stack Tab5)<br/>BMI270 -> 0xA5 0x84 (50Hz)"]
    D500["LD-D500 LiDAR (230400 bps)"]
  end

  NAV -->|"/cmd_vel"| SB
  NAV -->|"/chassis/cmd_vel_eff"| FB
  FB -->|"/foc/wheel_states (100Hz)"| SB
  IB -->|"/imu/data (50Hz)"| SB
  IB -->|"/imu/data"| LIDAR
  SUP <-->|"E-STOP / Fault"| FB
  SUP <-->|"E-STOP / ServoHealth"| SB
  SUP -->|"赤バナー / 解除要求"| WEB
  SB <-->|"USB-UART 115200 (v2 CRC-8)"| MAIN
  FB <-->|"USB x3 460800 (0xAA 0x55 CRC-8)"| FOC
  M5 -->|"USB CDC"| IB
  D500 -->|"USB-UART"| LIDAR
```

---

## 3. 現状診断（ベースライン `0ac9db7` の一次情報ファクト）

### 3.1 保全すべき既存資産
- **自動走行**: `ShortestSmoothPlanner`（SWAR JPS + G2 5次ベジェフィレット + ヒステリシス）、`ExactPathTracker`（50 Hz、Smith予測 + 曲率プレビュー + 積分横誤差補償）、3Dチルト補正付き `d500_node`、`component_container_mt` 統合済み。
- **FOC (`foc_sensorless` v0.6.0)**: Plan B は 2.0–6.5 motor rps で実測動作（`loopFOC = 11,765 Hz`）。v0.6.0 で `ActiveFluxOrtegaCore` + 2次PLL + Pulse IPD + d軸LESO + MTPA + VINサグ/OVPフォールドバックまでコード実装済み。
- **メインボード (`main_board`)**: `meister_protocol.*` をFWとPCで単一ソース共有、FEETECH STS3235 12V（ID 1–8）へ統合済み、E-STOP解除時の現在位置ラッチ＆ロールバック実装済み。

### 3.2 「品質100倍」を阻む構造的ボトルネック（すべて `file:line` で確認済み）
1. **FOCの実機未検証ギャップ・通信ボトルネック・電源単一設計**:
   - `firmware/foc_sensorless/README.md` / `docs/experiment-plan.md`: v0.6.0 Plan A（M10–M15）および 1:20 減速機組付後計測（M7, M8）が `★要確認★` のまま。本番速度が Plan B 6.0 rps（`0.17 m/s`）に固定。
   - `firmware/foc_sensorless/src/sl_drive.cpp` が **1,628行**（R1の5倍超）に肥大化。
   - `ros/src/umeonigiri_serial_bridge/src/foc_bridge_core.cpp` (597行) が 115200 bps テキストCSV前提で、CRC無し・パース負荷・ジッタが大きい。
   - 電源制限が「12V 6A ベンチ電源（`0.85 A/輪`）」に固定され、3S LiPo 本番プロファイル（セル過放電 `9.9 V` UVLO、ピーク登坂電流、I²t 熱保護）が未整備。
2. **メインボード通信・診断・全系安全連動の不足**:
   - `firmware/main_board/include/meister_protocol.h`: `0xA5` v1 は 1バイト単純XOR・シーケンス番号なし・ステア6ch凍結（実機4WSは4ch）。
   - `firmware/main_board/src/feedback.cpp:25`: `encoders[6] = {0}` を毎秒100回無駄送信する一方、STS3235 の実舵角・温度・電圧・負荷・ハードエラーがPCに上がらない。
   - `firmware/main_board/src/hal/bus_servo.cpp`: 単一レジスタ読み出しのみでバーストリード未実装。`MSTE_BUS_RESP_TIMEOUT_US` / `MSTE_BUS_INTER_FRAME_GAP_US` が `★要確認★`。
   - FOC 1基板の `#FAULT`・PCクラッシュ・STS過熱を全系連動停止させる `SafetySupervisor` が未実装。
3. **Sim→実機乖離と定量回帰ゲートの不在**:
   - `ros/src/umeonigiri_autonomy/launch/real_robot.launch.py:92,107`: `enable_foc_bridge:=false` / `use_encoder_feedback:=false` が既定。
   - `ros/src/umeonigiri_serial_bridge/include/.../serial_io.hpp:74`: IMU Yaw CW/CCW 符号に `TODO(verify)` 残存。
   - 追従誤差・ステア振動・動的回避・探索時間を自動採点して劣化をブロックするCIベンチマークが未整備。
4. **R1違反の巨大ファイル群**:
   - `auto_grasp_node.cpp` (2,731行), `yolo_grasp_node.cpp` (1,747行), `sl_drive.cpp` (1,628行), `shortest_smooth_planner_core.cpp` (1,580行), `app.js` (1,037行), `rknn_yolo.cpp` (1,005行), `map_view.js` (959行), `exact_path_tracker_core.cpp` (827行)。
5. **Web UI 地図消失バグ（`docs/pitfalls.md` P21）**:
   - `umeonigiri_webnav.launch.py:32` が `install/.../maps` を保存先にしているため、クリーンビルドで保存済み地図が消える。

---

## 4. 定量KPI & 受け入れ基準

| Track | 指標 | ベースライン (`0ac9db7`) | 目標値（受け入れ基準） | 計測手段 |
| :---: | :--- | :--- | :--- | :--- |
| **T1** | 直線/曲線 CTE (p95 / max) | 未自動計測 | **p95 ≤ 0.015 m / max ≤ 0.035 m** | `benchmark_autonomy.py` (`S1`/`S2`) |
| **T1** | ゴール到達精度 (XY / Yaw) | 設定 0.030 m / 0.050 rad | **実測 ≤ 0.020 m / ≤ 0.035 rad**（振動0） | `S1` 10回連続 |
| **T1** | ステア指令チャタリング RMS | ベースライン未取得 | **ベースライン比 ≥ 30% 低減** | `benchmark_autonomy.py` |
| **T1** | 動的障害物回避 / 未知探索 | 静的中心 | **衝突 0/5回** / 探索完了時間 **≥ 30% 短縮** | `S3` / `S4` シナリオ |
| **T1** | 実機6輪+IMU オドメトリドリフト | 既定オフ | **5 m直進+90°旋回 ドリフト < 2%** | 実機テスト + ROSBAGリプレイ |
| **T2** | FOC 安定速度域 & 効率 | Plan B 2.0–6.5 rps (7+不安定) | **0.5–10.0+ rps 安定** / 無負荷電力 **≥ 35% 削減** | `foc_bench_suite.py` + 電源計 |
| **T2** | FOC 2ch同時 `loopFOC()` 周波数 | 未計測（1ch 11.7 kHz） | **各チャネル ≥ 3,000 Hz**（目標 ≥ 5,000 Hz） | `?` / `FB_DUAL_STATE` |
| **T2** | FOC 過電流/熱/過放電保護 | OC + 500ms WDT | **±3.3 Aクリップ前 100%遮断** + I²t + 3S 9.9V UVLO | 意図的過負荷/電圧降下試験 |
| **T2** | PC↔FOC 3基板通信 | 115200 bps テキストCSV | **460800 bps バイナリCRC-8**、往復 **< 5 ms**、CRC誤り 0 | 100 Hz 10分連続負荷試験 |
| **T3** | `main_board` 通信信頼性 | `0xA5` v1 (XOR, seq無, 6ch) | **`0xA5 0x5A` v2 (CRC-8, seq, 4ch)**、100 Hz欠落 **< 0.01%** | `comm_check` v2 + `hz_measure` |
| **T3** | STS3235 全8軸ヘルス監視 | 位置のみ (J1/J3/J4) | **ID 1–8 全軸** 角度/負荷/電圧/温度/エラーを 12.5–25 Hz取得 | `/esp32/servo_health` 実測 |
| **T3** | 全系連動 E-STOP 応答時間 | 基板単体 | 4種異常注入すべてで **≤ 50 ms 全系停止** + 明示解除のみ | 異常注入結合テスト |
| **T4** | コード品質 & CIゲート | 最大 2,731行・手動検証 | 変更対象 **≤ 350–400行/ファイル**、`ci_quality_gate.sh` 終了コード 0 | `tools/ci_quality_gate.sh` |

---

## 5. フェーズ実行順序と依存関係

```mermaid
flowchart LR
  P0["Phase 0 (並列可)<br/>T1.4 回帰ベンチ基盤<br/>T2.1 sl_drive分割<br/>T3.1 v2仕様凍結<br/>T4.4 CIゲート雛形"]
  P1["Phase 1 (FW/通信刷新)<br/>T3.1+T3.2 0xA5 v2 & STSバースト<br/>T2.2+T2.4 安全保護 & 460800バイナリ"]
  P2["Phase 2 (制御極限化＆ベンチ)<br/>T2.3 Plan A+MTPA+無衝撃縮退 実機確定<br/>T1.1+T1.2+T1.3 Odom/追従/回避/探索"]
  P3["Phase 3 (全系安全＆UI統合)<br/>T3.3 SafetySupervisor全系E-STOP<br/>T4.1+T4.2+T4.3 WebUI/Vision/Arm"]
  P4["Phase 4 (実機本番受け入れ)<br/>6WD+4WS+LiDAR+IMU+E-STOP 連続試験"]

  P0 --> P1 --> P2 --> P3 --> P4
```

### 各フェーズの移行ゲート（次フェーズへ進む必須条件）
- **Phase 0 → 1**: `benchmark_autonomy.py` のベースラインJSON取得済み、`sl_drive.cpp` 分割後の全ビルド＆Unity全PASS。
- **Phase 1 → 2**: `0xA5 0x5A` v2 の `comm_check` 通過、FOC バイナリ通信の Unity/gtest 全PASS。
- **Phase 2 → 3**: FOC ベンチゲート（P1/M9, M7, M8, M10–M15）実測記録完了、自動走行ベンチ `S1–S4` 全基準クリア。
- **Phase 3 → 4**: 異常注入4パターン E-STOP ≤ 50 ms 合格、`tools/ci_quality_gate.sh --with-sim-bench` 終了コード 0。

---

## 6. リスク登録簿 & 緩和策

| リスク | 影響度 | 発生要因 | 緩和策（計画書に組込済） |
| :--- | :---: | :--- | :--- |
| 共有 `GPIO12` による非使用相の3相短絡ブレーキ発熱 | **致命** | 1chベンチ時にM1モータを接続したまま通電 | P1/M9 ゲートを必須化。2ch時は両ch同時初期化後にのみ `GPIO12` を有効化（T2.2）。 |
| INA240A2 `±3.3 A` 飽和による電流ループ破綻 | **致命** | 3S LiPo 本番プロファイルで電流上限を上げすぎる | 電源プロファイルに関わらず相電流ソフト上限 `2.50 A` / Hard-OC `3.10 A / 5 ms` を硬制約として分離（T2.2）。 |
| `0xA5` v2 移行時のPC/FW不整合によるリンク不通 | 高 | 片側だけマージする（R7違反） | 同一ブランチ/マージ単位で YAML→FW→PC→テスト→CLI を一括更新し `comm_check` で検証（T3.1）。 |
| 2ch同時駆動で `loopFOC()` が 3 kHz 未満に低下 | 高 | I2C/UART処理が Core 1 をブロック | Core 0 に I2C/VIN/UART を完全隔離、Core 1 を `loopFOC()` 専用化。未達時は Plan B 縮退（T2.3）。 |
| Gazebo LiDAR が Panfrost GL 3.3 で 0.1 m 固定故障（P13） | 中 | GPU描画で自動ベンチを実行 | `benchmark_autonomy.py` が強制的に `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` + `sensor_profile:=lite` を設定（T1.4）。 |
| `colcon build` クリーン実行でユーザー保存地図が消失（P21） | 中 | `install/` 配下への地図保存 | `~/.local/share/meister/maps`（`MEISTER_MAPS_DIR`）へ分離し、既存 `nav_world` はフォールバック読込（T4.1）。 |

---

## 7. 実行AIエージェント厳守規約（`AGENTS.md` 準拠）

1. **Worktree 必須（R13）**: `/home/so/Meister`（`main`）で直接編集・ビルド・コミットしない。必ず `git worktree add -b <type>/<topic> .worktrees/<topic> origin/main` で隔離作業する。
2. **未計測値の推測禁止（R4）**: 実機未測の定数（`MSTE_BUS_RESP_TIMEOUT_US`、バックラッシュ時間、3S LiPo実測特性、実機アーム幾何、ロッカー4軸並び等）は絶対に推測で埋めない。`★要確認★` とフェイルクローズ（`geometry_verified=false` 等）を維持する。
3. **1ファイル1責務（R1）**: 新規・リファクタ対象ファイルは原則 **≤ 350行（上限 400行）**。巨大ファイルへの追記を禁止。
4. **単一出所（R2）**: 物理定数・軸数・ピン・値域は `ros/config/meister_robot.yaml` → `python3 tools/gen_config.py` → `generated_config.h` のみで定義。通信プロトコル（`meister_protocol.*` / `sl_protocol.*`）も FW と PC で同一ソースをコンパイル。
5. **破壊的変更の一括整合（R7）**: プロトコル v2・FOCバイナリ通信は FW / PC / ツール / テスト / ドキュメントを1単位で完結させる。
6. **4語彙での正直な検証報告（R10）**: 完了報告では全項目を **一次情報で確認 / 実測 / 要確認 (`★要確認★`) / ✗未検証** に分類し、`file:line` を添える。未実測ハード動作を「問題なし」と書かない。
7. **静的初期化順序の禁止（R11）**: FW 側で翻訳単位を跨ぐ静的オブジェクト参照を作らない。
8. **全ビルド＆テスト通過ゲート（R6）**:
   ```bash
   python3 tools/gen_config.py --check
   ./build
   (cd firmware/main_board && pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart && pio test -e native)
   (cd firmware/foc_sensorless && pio run -e openloop_m0 -e sensorless_m0 -e openloop_front -e sensorless_front && pio test -e native)
   (cd ros && colcon test && colcon test-result --verbose)
   ```

---

## 8. 他AIセッションへの起動プロンプト（トラック別コピペ用）

### 汎用テンプレート
```text
リポジトリ /home/so/Meister の「品質100倍化計画」を実行してください。
着手前に必ず以下3ファイルを読み込み、設計仕様と規約を完全に把握してください：
1. AGENTS.md
2. docs/superpowers/plans/2026-12-21-quality-100x/00-MASTER-PLAN.md
3. docs/superpowers/plans/2026-12-21-quality-100x/<TRACK_FILE>

今回の担当タスク: <例: Track 2 の T2.1 と T2.2>

厳守事項:
- AGENTS.md R13 に従い、/home/so/Meister から .worktrees/<topic> に worktree を切って全作業を行うこと（main を直接編集しない）。
- 変更・新規ファイルは原則 350行以下（R1）。
- 実機計測が必要な定数は推測で埋めず（R4）、★要確認★ とフェイルクローズを維持すること。
- 完了時に該当タスクの DoD と全ビルド・テストを実行し、file:line 付きの検証結果（一次情報で確認 / 実測 / 要確認 / ✗未検証）を報告すること。
```

### 並列実行時の推奨セッション分割（最大4並列・ファイル競合最小）
- **AI-A**: `01-TRACK-AUTONOMY.md` — **T1.4**（ベンチ基盤）→ **T1.2**（プランナ/トラッカ分割＋ステア補償）→ **T1.3**（動的回避・探索）
- **AI-B**: `02-TRACK-FOC-SENSORLESS.md` — **T2.1**（`sl_drive.cpp` 分割）→ **T2.2**（安全保護＋デュアル電源）→ **T2.3**（制御強化＋ベンチスイート）
- **AI-C**: `03-TRACK-MAIN-BOARD.md` — **T3.1**（`0xA5 0x5A` v2 一括刷新）→ **T3.2**（STSバーストリード＋100 Hzスケジューラ）
- **AI-D**: `04-TRACK-ECOSYSTEM.md` — **T4.4**（`ci_quality_gate.sh`）→ **T4.1**（WebUI P21修正・分割）→ **T4.2 / T4.3**（Vision / Arm 分割）
- ※ `umeonigiri_serial_bridge` に触れる **T1.1 / T2.4 / T3.1 / T3.3** は競合を避けるため、**T3.1 → T2.4 → T1.1 → T3.3** の順で直列マージする。
