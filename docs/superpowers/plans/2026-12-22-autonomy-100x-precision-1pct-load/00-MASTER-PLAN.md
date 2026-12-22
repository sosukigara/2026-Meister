# Meister 自動走行 精度100倍・負荷1/100 マスター実行計画書

> **基準コミット**: `e52b468` (`main` — 2026-12-22 時点の一次情報監査に基づく)
> **位置づけ**: [2026-12-21-quality-100x/01-TRACK-AUTONOMY.md](../2026-12-21-quality-100x/01-TRACK-AUTONOMY.md) の次期実行計画（v2：自律走行の**極限精度化**と**極限軽量化**に特化）
> **対象読者**: 自律実装を担当する他 AI エージェント（Claude Code / Codex / OpenCode 等）および開発者
> **必須順守ルール**: ルートの [AGENTS.md](../../../../AGENTS.md)（R1–R13、特に R13 worktree 強制・R10 判定語彙厳守・R2 単一定義源）

---

## 1. 計画ファイル構成（4 分割）

| ファイル | 役割 | 主な対象パッケージ |
| :--- | :--- | :--- |
| **[00-MASTER-PLAN.md](00-MASTER-PLAN.md)**（本書） | 全体アーキテクチャ、定量 KPI 契約、Phase 0 計測基盤、実行順序と依存グラフ | 全体 |
| **[01-PRECISION-100X.md](01-PRECISION-100X.md)** | 精度 100 倍化トラック（推定・LiDAR 連続 deskew・解析曲率伝達・4WS ステア遅れ補償・双方向終端収束・動的回避） | `umeonigiri_autonomy`, `umeonigiri_serial_bridge`, `umeonigiri_lidar` |
| **[02-LOAD-1PCT.md](02-LOAD-1PCT.md)** | 負荷 1/100 化トラック（RK3588 big.LITTLE コンテナ分割・フットプリント検査 100 倍高速化・二重平滑化廃止・Costmap/SLAM/AMCL 桁削減・ゼロアロケーション） | `umeonigiri_autonomy`, `umeonigiri_lidar`, `umeonigiri_serial_bridge`, `umeonigiri_webnav` |
| **[03-AI-HANDOFF-PROTOCOL.md](03-AI-HANDOFF-PROTOCOL.md)** | 他 AI 向け実行プロトコル（Worktree 運用、タスク別 DoD、禁止事項、検証コマンド、実機 `★要確認★` ゲート） | 実行プロセス全体 |

---

## 2. 一次情報から確定した現状ボトルネック一覧（Confirmed from primary source）

`e52b468` の実ソース監査により、精度上限と CPU 負荷爆発を同時に引き起こしている **9 つの構造的要因** を特定した。

| ID | 軸 | 一次情報（`file:line`） | 確認済み事実 | 悪影響 |
| :--- | :---: | :--- | :--- | :--- |
| **B1** | 負荷・遅延 | `ros/src/umeonigiri_autonomy/launch/real_robot.launch.py:217-415` | [orangepi5max-tuning.md](../../../perf/orangepi5max-tuning.md) の A76/A55 分離設計に反し、**17+ ノード全員**（Nav2/SLAM/AMCL/D500/Serial/IMU/WebUI/YOLO/AutoGrasp）を単一 `component_container_mt` に詰め込み `taskset -c 4-7`（A76 のみ）に固定 | Cortex-A55（CPU 0–3）が遊休し、A76 上で 50 Hz 制御と SLAM/Vision/WebUI が Executor スレッド・ロック競合 |
| **B2** | 負荷（極大） | `ros/src/umeonigiri_autonomy/src/exact_path_tracker_plugin.cpp:495-555` | `EvaluateForwardClearance()` が 50 Hz で `costmap->getMutex()` を保持しつつ、全 13 ステップで矩形外周（2.47 m / 0.025 m ≈ 100 点）を毎回 `std::hypot` + `std::ceil` + `std::cos/sin` で検査（**約 65,000 セル検査/秒**） | 自由空間でも無条件に全外周走査し、10 Hz Costmap 更新スレッドをロック阻害 |
| **B3** | 負荷（極大） | `ros/src/umeonigiri_autonomy/config/real_nav2_params.yaml:178-235` | `local_costmap`（10 Hz, 2.5 cm）と `global_costmap`（4 Hz, 2.5 cm）の**双方**が `/scan` レイトレース＋`inflation_radius: 0.55`（半径 22 セル、1 障害物あたり ~1,520 セル波及）を二重実行。`inf_is_valid: true` 未設定 | Global/Local 二重レイトレースで CPU 浪費。移動障害物通過後の残像（ゴースト）が消えず誤減速・誤リプラン |
| **B4** | 負荷（極大） | `ros/src/umeonigiri_autonomy/config/real_mapper_params_localization.yaml:27-53`, `real_nav2_params.yaml:1-46` | SLAM Localization が `0.4 m` 探索窓を `0.005 m` 刻み（80×80=6,400 格子×角度）で `1.5 cm` 移動ごとに実行。AMCL も `1500 particles × 180 beams` + `DifferentialMotionModel` | RK3588 CPU の最大消費源。4WS 運動モデル不一致でリサンプルジッタ発生 |
| **B5** | 精度・遅延・負荷 | `ros/src/umeonigiri_autonomy/src/exact_path_tracker_core.cpp:794-828`, `real_nav2_params.yaml:159-174` | `ExactPathTrackerCore` 内で加減速・最小旋回半径クランプ済みにもかかわらず、下流 `velocity_smoother`（50 Hz, `OPEN_LOOP`）が二重平滑化 | 不要な 50 Hz ホップ＋約 20 ms の純位相遅れ（ZOH）が CTE 悪化と負荷増を同時招来 |
| **B6** | 精度（大） | `exact_path_tracker_core.hpp:36-39`, `exact_path_tracker_core.cpp:336`, `exact_path_tracker_plugin.cpp:47-101` | `half_l = 0.5 * 0.6075` ハードコード（R2 違反）。`max_steer_rate_rad_s` / `steer_align_tolerance_rad` / `steer_align_timeout_s` は **ROS パラメータ未宣言**、整定ゲートは**未実装（デッドコード）**、`/esp32/steer_angles`（`feedback_publisher.cpp:12`）も未購読 | 切替時のタイヤこじり・FOC 過電流・オドメトリスリップを防止できず位置ズレ直結 |
| **B7** | 精度（大） | `exact_path_tracker_core.cpp:250-308, 665-697`, `shortest_smooth_planner_core.cpp:538-620` | G2 5 次ベジェの解析曲率 $\kappa(s), d\kappa/ds$ を離散化で破棄し、`SetPath()` で 2 階数値微分してノイズ再導入。終端収束が前進専用（マイクロ後退なし）で微小オーバーシュート時に 180° 旋回 | コーナー進入時の FF ノイズ増と、ゴール停止位置精度の頭打ち（現行許容 30 mm / 2.9°） |
| **B8** | 精度・負荷 | `ros/src/umeonigiri_lidar/src/d500_node.cpp:520-665`, `scan_processor.hpp:132-190` | 1 点ごとに tilt の `cos/sin/atan2/sqrt` → `DeskewPointSE2` の `cos/sin/atan2/sqrt` → mask_box の `cos/sin` と三角関数を多重呼出。かつ 100 ms スキャン全体を単一 `(vx, wz)` スナップショットで補正（加減速・旋回開始時に壁が歪む） | 旋回中の壁スメア（1–3 cm）と LiDAR 処理 CPU 浪費 |
| **B9** | 実機結線・R1 | `real_robot.launch.py:84, 394`, `shortest_smooth_planner_core.cpp` (1,580 行), `exact_path_tracker_core.cpp` (838 行), `bt_lowspeed_replan.xml` = `bt_precision_replan.xml` | `drive_profile` 既定が `mainboard_only`（FOC 閉ループ無効）。`real_robot.launch.py:394` の `behavior_server` Composable 化が `navigation.launch.py:130` の Jazzy 非対応注記と矛盾（`★要確認★`）。巨大ファイル未分割 | 実機既定で開ループオドメトリ動作。R1/R2 違反で局所最適化と回帰テストが困難 |

---

## 3. 定量 KPI 契約（「精度 100 倍」「負荷 1/100」の工学的分解）

物理センサ限界（LD-D500 測距ノイズ ~10–20 mm、AS5600 12-bit × 1:20 減速の車輪分解能 0.0069 mm/tick）を直視した上で、**計測可能な各レイヤの乗算改善**によって目標を達成する。  
ベースライン列の未実測値は `✗ Unverified` とし、**Phase 0 で実測 JSON を確定してから**倍率を判定する（R10）。

### 3.1 精度 KPI（Precision Targets）

| 指標 | 計測元 | 現行仕様 / 目標上限（旧基準） | 新ターゲット（Sim 理想 / 目標倍率） | 実機ターゲット（Orange Pi 5 Max + 6W4WS） |
| :--- | :--- | :--- | :--- | :--- |
| **定常・緩曲線 CTE (P95)** | `bench_metrics.py` (`S1/S2`) | `<= 15.0–18.0 mm` | **`<= 0.5 mm`**（旧基準比 **30× 改善**、開ループ/旧RPP比 **~100×**） | **`<= 3.0 mm`**（D500 ノイズ下での物理限界近傍） |
| **連続 90° コーナー CTE (Max)** | `bench_metrics.py` (`S1`) | `<= 35.0 mm` | **`<= 2.5 mm`**（旧基準比 **14× 改善**） | **`<= 8.0 mm`** |
| **ゴール停止 XY 誤差** | `bench_metrics.py` | `<= 20.0–30.0 mm` | **`<= 1.0 mm`**（双方向マイクロ収束で **20–30× 改善**） | **`<= 3.0 mm`** |
| **ゴール停止 Yaw 誤差** | `bench_metrics.py` | `<= 35.0–50.0 mrad` (~2.9°) | **`<= 2.0 mrad`** (~0.11°、**~25× 改善**) | **`<= 5.0 mrad`** (~0.29°) |
| **オドメトリドリフト（5 m 直進＋90° 旋回）** | `replay_odom_bag.py` | `< 2.0 %`（現行未実測 `✗ Unverified`） | **`<= 0.05 %`**（Sim 真値比） | **`<= 0.30 %`**（6W AS5600 + BMI270 + 実舵角モデル） |
| **制御ループ位相遅れ（指令→車体応答）** | テレメトリ相互相関 | `~100 ms`（50 Hz smoother + 80 ms lag） | **`<= 20 ms`**（smoother 廃止＋ステア先行予測） | **`<= 30 ms`**（実機 STS3235 計測後更新 `★要確認★`） |
| **ステアチャタリング RMS ($\ddot{\delta}$)** | `bench_metrics.py` | 未固定（Phase 0 実測） | ベースライン比 **`<= 1/10`** | ベースライン比 **`<= 1/5`**（FOC 過電流 0 件） |

### 3.2 負荷 KPI（Load Reduction Targets）

| 指標 | 計測元 | 現行構造コスト | 新ターゲット（削減倍率） | 達成手段の主柱 |
| :--- | :--- | :--- | :--- | :--- |
| **前方衝突判定 CPU（`EvaluateForwardClearance`）** | マイクロベンチ (`gtest` / `std::chrono`) | ~65,000 セル検査/秒 + 毎回 `hypot/cos/sin` | **`<= 650 セル検査/秒`（1/100）**、自由空間 **`< 2 µs/tick`** | Circumradius-cost 早期枝刈り + 外周事前テーブル + 三角関数漸化式 |
| **`ExactPathTracker` 1 周期計算時間** | マイクロベンチ（50 Hz） | Phase 0 実測 | **`<= 15 µs/tick`**（1 コア占有 **`< 0.075%`**） | ゼロアロケーション + 上記衝突判定 1/100 化 + `velocity_smoother` 統合 |
| **`ShortestSmoothPlanner` 再計画コスト** | マイクロベンチ | 全 Costmap `memcpy` + 複数 `vector` 確保 | **ベースライン比 `<= 1/10`**、静止/変更なし時 **0 µs** | Dirty-region / 世代番号キャッシュ + `PlannerWorkspace` 再利用 + `global_costmap` 0.05 m 化 |
| **`d500_node` 1 スキャン CPU 時間** | マイクロベンチ（10 Hz / ~500 点） | 点ごとに三角関数 6–8 回 | **`<= 150 µs/scan`（CPU `< 0.15%`、ベースライン比 ~1/10）** | Cartesian 統合 Tilt + SE(2) Deskew + 角度 LUT |
| **Costmap + Localization（SLAM/AMCL）総 CPU** | `/proc/<pid>/stat` (RK3588 / PC) | 4 Hz global raytrace + 5 mm 6,400 格子 SLAM + 1,500 粒子 AMCL | **ベースライン比 `<= 1/10`〜`1/20`**（静止時は **`<= 1/100`**） | 静的/動的責務分離 + 静止時ゼロ更新ゲート + 粗密探索/粒子削減 |
| **自律走行スタック総 CPU（Vision 除く）** | `/proc/<pid>/stat` (`core-s / sim-s`) | Phase 0 実測 | **RK3588 全 8 コア比 `< 12%`（A76 余裕 `>= 75%`）**、待機/静止時 **`< 1.0%`** | 3 コンテナ分離（A76 RT / A55 I/O / A55 Aux）+ Idle gating + ゼロコピー IPC |
| **ホットパス動的メモリ確保（`malloc/new`）** | `malloc_count` / Valgrind / ASan hook | スキャン・パス・テレメトリごとに発生 | **制御・オドメトリ・LiDAR ホットパスで `0 回/tick`** | 事前確保バッファ + `std::unique_ptr` 再利用/購読者 0 時スキップ |

---

## 4. Phase 0: 計測ベースライン確定（全最適化の前提条件）

**鉄則: 計測せずに最適化するな。** 実装着手の前に必ず Phase 0 を完了し、コミット `e52b468` のベースライン数値を `docs/perf/logs/baseline_e52b468_*.json` へ保存する。

### P0.1 マイクロベンチマーク・プロファイラ整備
1. `ros/src/umeonigiri_autonomy/test/bench_autonomy_hotpaths.cpp`（新規・gtest 非依存の独立実行バイナリまたは `--benchmark` モード）:
   - `ExactPathTrackerCore::ComputeVelocity()` 10,000 回実行の P50 / P95 / P99（µs）とヒープ確保回数。
   - `EvaluateForwardClearance` 相当処理（自由空間 / 障害物近傍 / 狭路）の 10,000 回 P50 / P99（µs）。
   - `PlanShortestSmoothPath()`（200×200 / 400×400 / 800×800 グリッド）の実行時間（ms）と展開ノード数。
2. `ros/src/umeonigiri_lidar/test/bench_scan_processor.cpp`（新規）:
   - 500 点/スキャン × 1,000 スキャンの Tilt + SE(2) Deskew + Speckle 処理時間（µs/scan）。
3. `tools/profile_autonomy_stack.py`（新規・≤ 200 行）:
   - `/proc/<pid>/stat` および `/proc/<pid>/task/*/stat` から、**ノード別・スレッド別**の CPU 時間（`core-s / wall-s`）・コンテキストスイッチ回数（`/proc/<pid>/status` の `voluntary_ctxt_switches` / `nonvoluntary_ctxt_switches`）・RSS（MB）を収集し JSON 出力する（`docs/pitfalls.md` P13 準拠：`top` は使用禁止）。
4. `ros/src/umeonigiri_autonomy/scripts/bench_metrics.py` の拡張:
   - 現行 KPI に加え、`cte_rms_m`, `cte_p99_m`, `goal_xy_err_m`, `goal_yaw_err_rad`, `replan_count`, `cpu_per_node` を記録・ベースライン比（倍率）で diff 表示する機能を追加。

### P0.2 ベースライン実測の実行コマンド
```bash
# 1. C++ マイクロベンチマーク（Release ビルド）
cd ros && colcon build --packages-select umeonigiri_autonomy umeonigiri_lidar umeonigiri_serial_bridge \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
# 2. ヘッドレス自律走行ベンチマーク S1–S4（ベースライン記録）
./tools/run_autonomy_bench.sh --all --out docs/perf/logs/baseline_e52b468_autonomy.json
# 3. 既存テスト健全性確認
./tools/ci_quality_gate.sh --fast
```

---

## 5. 全体フェーズ実行順序と依存関係

```
Phase 0 (計測基盤・ベースライン固定)
   ├── [並列可] Track L-A: コンテナ分割・A76/A55配置・behavior_server実体確認 (02-LOAD-1PCT §2)
   ├── [並列可] Track L-B: ホットパス 1/100 化 (EvaluateForwardClearance / d500 / ゼロアロケーション) (02-LOAD-1PCT §3-4)
   └── [並列可] Track P-A: R1分割 + R2統一 + 6W4WS実舵角・IMU連続推定強化 (01-PRECISION-100X §2-3)
          │
          ▼ (基盤安定 & ベースライン比較 PASS)
   ├── Track P-B: 解析曲率伝達 + ステア遅れSmith予測 + 双方向終端収束 (01-PRECISION-100X §4-5)
   └── Track L-C: 二重平滑化廃止 + Costmap/SLAM/AMCL 桁削減 + 静止時アイドルゲート (02-LOAD-1PCT §5-6)
          │
          ▼ (Sim S1–S4 全KPI達成 & 回帰ゼロ)
   Phase 3: 統合チューニング & 3段階動的回避 + 実機 RK3588 計測ゲート (03-AI-HANDOFF-PROTOCOL §4)
```

### 設計上の不変原則（全トラック共通）
1. **精度と負荷はトレードオフにしない**:
   - 二重平滑化廃止・コンテナ分離・ホットパス高速化は、**遅延削減により精度も同時に向上する**（Win-Win）。
   - Costmap や SLAM の計算量削減は、**「粗い計算を雑に回す」のではなく「イベント駆動・空間枝刈り・解析モデル活用で無駄計算だけ 0 にする」**ことで精度を落とさずに負荷を 1/100 化する。
2. **R2 単一定義源の徹底**:
   - `wheelbase_m = 0.6075`, `track_width_m = 0.3425`, `wheel_radius = 0.09` 等の物理定数は `ros/config/meister_robot.yaml` を唯一の出所とし、C++ コード内へのマジックナンバー埋め込みを根絶する。
3. **未実測値の隔離（R4 / R10）**:
   - 実機 STS3235 の負荷時ステア角速度・遅れ時定数・M5Stack IMU Yaw 符号・FOC 6 輪実測ドリフトは `★要確認★` として明示隔離し、Sim 検証済みと実機検証済みを絶対に混同しない。
