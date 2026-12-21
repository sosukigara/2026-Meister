# Track 1: 自動走行システム 品質100倍化 実装仕様書

> **親計画書**: [00-MASTER-PLAN.md](00-MASTER-PLAN.md)
> **対象**: `ros/src/umeonigiri_autonomy/`, `ros/src/umeonigiri_serial_bridge/` (オドメトリ/運動学), `ros/src/umeonigiri_lidar/`, `ros/src/umeonigiri_webnav/src/coverage_planner.cpp`
> **重点軸**: **D（自動回帰ベンチ基盤）→ A（追従精度・滑らかさ・ステア応答補償）→ 実機6輪オドメトリ統合 → C（動的障害物回避・高速探索）**

---

## 1. 一次情報ベースラインと構造的課題

| ファイル | 行数 | 確認済み課題（`file:line`） |
| :--- | :---: | :--- |
| `ros/src/umeonigiri_autonomy/src/shortest_smooth_planner_core.cpp` | 1,580 | R1の5倍超。`SnapToFreeCell`(:141), `LineOfSightClear`(:183), `FilletIsCollisionFree`(:589), `PlanShortestSmoothPath`(:725), `PlanWithPathHysteresis`(:1364) が1ファイルに混在。 |
| `ros/src/umeonigiri_autonomy/src/exact_path_tracker_core.cpp` | 827 | `PredictPoseWithLag`(:114), `SetPath`(:149), `RebuildVelocityProfile`(:307), `ComputeVelocity`(:433) が混在。STS3235 の実ステア角速度上限による `|dk/ds|` 速度制限が未実装。 |
| `ros/src/umeonigiri_autonomy/src/exact_path_tracker_plugin.cpp` | 657 | 前方衝突予測が「障害物検知→減速/停止」中心で、ローカル回避バイアスや3段階エスカレーションが未実装。 |
| `ros/src/umeonigiri_serial_bridge/include/.../ackermann_imu_odometry.hpp` | 486 | 6輪トリム平均・4WS構造的速度差補正・ZUPTは実装済みだが、3D斜面射影（`cos(pitch)`）と各輪モデル残差ベースの個別スリップ隔離が未実装。 |
| `ros/src/umeonigiri_serial_bridge/src/serial_bridge_node.cpp` | 553 | `/foc/wheel_states` 購読(:255)は実装済みだが、`real_robot.launch.py:92` で `enable_foc_bridge:=false` が既定のため実機標準経路で無効。`serial_io.hpp:74` に IMU Yaw 符号 `TODO(verify)` 残存。 |
| `ros/src/umeonigiri_autonomy/config/real_nav2_params.yaml` | 262 | `max_linear_vel: 0.17` 固定。Plan A 実機合格後の速度開放オーバーレイが未整備。 |

---

## 2. タスク詳細仕様

### T1.4 [最優先・Phase 0] ヘッドレス自動回帰テスト＆定量ベンチマーク基盤

#### 2.1 新規作成ファイル
1. `ros/src/umeonigiri_autonomy/scripts/benchmark_autonomy.py`（≤ 350行）
2. `ros/src/umeonigiri_autonomy/scripts/bench_metrics.py`（≤ 250行：メトリクス計算・JSON/Markdown出力・合否判定）
3. `ros/src/umeonigiri_autonomy/scripts/replay_odom_bag.py`（≤ 250行：実機 MCAP/DB3 ROSBAG リプレイによるオドメトリ評価）
4. `tools/run_autonomy_bench.sh`（≤ 100行：環境変数設定＋ワンコマンド実行ラッパ）
5. `ros/src/umeonigiri_autonomy/worlds/dynamic_obstacle.sdf`（`S3_dynamic_obstacle` 用：直線・交差点に横断する移動障害物アクタを配置）

#### 2.2 必須実行環境（`docs/pitfalls.md` P13 / P19 厳守）
- `benchmark_autonomy.py` は子プロセス起動時に必ず以下を注入する：
  - `LIBGL_ALWAYS_SOFTWARE=1`, `GALLIUM_DRIVER=llvmpipe`, `MEISTER_GL=software`
  - `sensor_profile:=lite`（LiDAR 360 pts/5 Hz、カメラ 320×240/5 Hz）
  - 起動後、`/scan` の `ranges` が全点 `0.092–0.130 m` 固定でないことを最初にアサートする（P13 異常検知）。

#### 2.3 4つの標準ベンチマークシナリオと合格基準

| ID | ワールド | テスト内容 | タイムアウト | 合格基準 |
| :--- | :--- | :--- | :---: | :--- |
| `S1_maze_precision` | `maze.sdf` | 連続90°コーナー＋狭路＋最終姿勢整列（3ウェイポイント周回） | 180 s | `cte_p95 <= 0.015 m`, `cte_max <= 0.035 m`, `goal_xy <= 0.020 m`, `goal_yaw <= 0.035 rad`, `collision == 0` |
| `S2_warehouse_long` | `warehouse.sdf` | 長距離直線→緩曲線→ゴール整列（最高速到達・ヒステリシス安定性） | 240 s | `cte_p95 <= 0.018 m`, `replan_jump_count == 0`, `collision == 0` |
| `S3_dynamic_obstacle` | `dynamic_obstacle.sdf` | 走行進路を時速 0.25 m/s で横切る動的障害物×2回 | 180 s | `collision == 0`, `min_obstacle_dist >= 0.08 m`, 5回連続完走 |
| `S4_unknown_explore` | `maze.sdf` (mapping) | SLAM + `coverage_planner` 未知環境全面探索 | 300 s | 既知面積率 `>= 90%`, ベースライン比完了時間 `>= 30%` 短縮, 無限リトライ `0` |

#### 2.4 出力 JSON スキーマ & 指標定義
```json
{
  "commit": "0ac9db7",
  "scenario": "S1_maze_precision",
  "passed": true,
  "metrics": {
    "cte_p95_m": 0.011,
    "cte_max_m": 0.028,
    "goal_xy_err_m": 0.014,
    "goal_yaw_err_rad": 0.021,
    "steering_chatter_rms_rad_s2": 0.42,
    "collision_count": 0,
    "stuck_recovery_count": 0,
    "mission_time_s": 64.2,
    "rtf_mean": 0.85,
    "cpu_core_sec_per_sim_sec": 1.12
  },
  "failures": []
}
```
- **CTE**: 各制御周期の真値ポーズ（Gazebo `/model/umeonigiri/pose` または `/odom`）から直近 `/plan` ポリラインへの最短垂線距離。
- **Steering chatter RMS**: `/cmd_vel` 由来または4WS前輪目標舵角 $\delta_k$ の2階差分 $\sqrt{\frac{1}{N}\sum \left(\frac{\delta_{k+1} - 2\delta_k + \delta_{k-1}}{\Delta t^2}\right)^2}$。
- **CPU負荷（P13準拠）**: `top` ではなく `/proc/<pid>/stat` の `utime + stime` を計測ウィンドウで積分し、シミュレーション経過時間で除算。

---

### T1.1 実機6輪AS5600 + BMI270 IMU センサーフュージョン統合

#### 2.1 `ackermann_imu_odometry.hpp` の数式・機能強化
1. **3D斜面射影（ピッチ角補償）**:
   - `UpdateImuSample()` に `double pitch_rad = 0.0, double roll_rad = 0.0`（既定0で後方互換）を追加。
   - 水平面への並進速度射影: $v_{x,\text{horiz}} = v_x \cos(\text{pitch})$（$|\text{pitch}| > 45^\circ$ は異常値としてクランプ）。
2. **6輪個別モデル残差スリップ検知（4WS幾何整合）**:
   - 4WS逆相旋回時の各輪理論速度を幾何から計算：
     $$v_{i,\text{pred}} = \text{sign}(v_x) \sqrt{(v_x - \omega_z y_i)^2 + (\omega_z x_i)^2}$$
     （その場旋回 $|v_x| < 0.01$ 時は $v_{i,\text{pred}} = \omega_z \text{sign}(-y_i)\sqrt{x_i^2 + y_i^2}$）。
   - 各輪残差 $r_i = |v_{i,\text{meas}} - v_{i,\text{pred}}|$ を評価し、$r_i > \text{slip\_wheel\_residual\_mps}$ の車輪を「空転/スタック輪」として平均計算から除外（最大2輪まで除外可）。
   - 3輪以上が同時スリップした場合は並進共分散を `slip_max_cov_scale`（最大 10.0）へ膨張し、AMCL/SLAM が LiDAR スキャンを優先するよう誘導。
3. **センサーヘルス＆フォールバック**:
   - `/foc/wheel_states` 途絶（`> 0.25 s`）時は開ループ推定へ無衝撃切替し、`OdometryState::degraded_flags` を立てて `/diagnostics` へ `WARN` を発行。

#### 2.2 `real_robot.launch.py` & `serial_bridge_node.cpp` 変更
- `real_robot.launch.py` に `drive_profile` 引数を追加：
  - `foc_production`（新推奨）: `enable_foc_bridge:=true`, `use_foc_wheel_feedback:=true`, `foc_baud:=460800`
  - `mainboard_only`（ベンチ互換）: `enable_foc_bridge:=false`
- `serial_bridge_node.cpp`: `/imu/data` からクォータニオン→(roll, pitch, yaw) を抽出し、`UpdateImuSample(yaw, pitch, roll, gyro_z, now_s)` へ渡す。
- `serial_io.hpp:74` の `TODO(verify)` 解消：実機 M5Stack Tab5 を反時計回り（CCW = +Z）に90°回転させ、`/imu/data` の `yaw` が `+1.57 rad` 増加することを実測確認し、テストで固定。

#### 2.3 gtest 追加マトリクス（`ros/src/umeonigiri_serial_bridge/test/test_odometry.cpp`）
- `SlopePitchProjectionReducesHorizontalDistance`: ピッチ 20° 登坂時に水平走行距離が $\cos(20^\circ)$ 倍になること。
- `SingleWheelSpinExcludedByResidual`: 6輪中1輪（FL）が空転（2倍速）しても `vx` 誤差が 1% 未満かつ `slip_detected` が過剰発報しないこと。
- `MultiWheelSlipInflatesCovariance`: 4輪同時空転時に `slip_cov_scale >= 4.0` となること。
- `FocWheelTimeoutFallsBackGracefully`: `/foc/wheel_states` が 0.3 s 途絶えても速度スパイク無しで開ループへ移行すること。
- `InPlace4wsPivotDoesNotFalseTriggerSlip`: 4WSその場旋回（`vx=0, wz=0.8`）でコーナー輪と中間輪の速度差をスリップ誤検知しないこと。

---

### T1.2 追従精度・滑らかさの極限化（モジュール分割 ＋ ステア応答補償）

#### 2.1 R1 準拠のファイル分割マップ

**`shortest_smooth_planner_core.cpp` (1,580行) の分割**:
| 新規ファイル | 移動する関数・責務（元行番号） | 目安行数 |
| :--- | :--- | :---: |
| `planner_grid_utils.cpp` | `SnapToFreeCell` (:141), `LineOfSightClear` (:183), コスト評価・SWARヘルパ | ~260 |
| `jps_search.cpp` | `HeapNode` (:21), `PlannerWorkspace` (:26), コスト蓄積型 SWAR JPS 探索部 | ~320 |
| `g2_fillet_smoother.cpp` | `FilletIsCollisionFree` (:589), `CollapseChamferedCorners` (:622), `ComputeMaxCurvature` (:684), G2 5次ベジェフィレット生成＆再サンプリング | ~340 |
| `shortest_smooth_planner_core.cpp` | `SanitizePlannerConfig` (:707), `PlanShortestSmoothPath` (:725) オーケストレーション, `PlanWithPathHysteresis` (:1364) | ~280 |

**`exact_path_tracker_core.cpp` (827行) の分割**:
| 新規ファイル | 移動する関数・責務（元行番号） | 目安行数 |
| :--- | :--- | :---: |
| `tracker_velocity_profile.cpp` | `SetPath` (:149) の幾何前計算, `RebuildVelocityProfile` (:307)（曲率＋ステア角速度制限＋加減速前後パス） | ~300 |
| `tracker_kinematics_guard.cpp` | `PredictPoseWithLag` (:114), `Sample*Near` (:371–412), ステア整定待ち＆曲率制約クランプ | ~240 |
| `exact_path_tracker_core.cpp` | `ComputeVelocity` (:433), Smith予測横誤差制御・積分抗ワインドアップ・ゴール整列状態機械 | ~280 |

#### 2.2 STS3235 実ステア応答遅れ＆曲率変化率 `|dk/ds|` 速度プロファイル制限
counter-phase 4WS（前後輪対称ステア、ホイールベース $L = 0.6075\text{ m}$）では、目標曲率 $\kappa(s)$ に対する前後輪舵角は $\delta(s) = \arctan\left(\frac{L}{2}\kappa(s)\right)$ となる。これを時間微分すると：
$$\dot{\delta} = \frac{(L/2) \cdot (d\kappa/ds) \cdot v}{1 + (L/2)^2 \kappa^2}$$
STS3235 12V の実負荷下ステア角速度上限を $\dot{\delta}_{\max}$（既定 `2.2 rad/s` — 無負荷 `4.7 rad/s` の約47%、実機計測後に更新 `★要確認★`）とすると、ステアが追従可能な最大並進速度は：
$$v_{\text{steer\_rate}}(s) = \frac{\dot{\delta}_{\max} \left(1 + (L/2)^2 \kappa(s)^2\right)}{(L/2) |d\kappa/ds| + \varepsilon}$$
これを `RebuildVelocityProfile()` の各サンプル速度上限 $v_{\text{ref}}[i] = \min(v_{\max}, v_{\text{lat}}[i], v_{\text{steer\_rate}}[i])$ に組み込み、前後方向加減速パスを通す。

#### 2.3 実舵角フィードバック連携 & Kターン整定待ち
- `ExactPathTracker` に Track 3（`kFbSteerAngle` → `/esp32/steer_angles`）の現在舵角購読を追加（未受信時は目標舵角の1次遅れ推定値でフォールバック）。
- **前進↔後退切替／その場旋回進入時の整定ゲート**:
  - 指令舵角と実舵角の最大誤差が `steer_align_tolerance_rad`（既定 `0.10 rad ≈ 5.7°`）を超えている間、並進速度 `vx` を `0.0` にホールドし、タイヤこじりによる FOC 過電流（`OC_HARD`）とオドメトリスリップを防止する（最大待ち時間 `steer_align_timeout_s = 0.6 s` でタイムアウト解除）。

#### 2.4 Plan A 合格後の速度プロファイル切替
- `ros/src/umeonigiri_autonomy/config/foc_plana_overlay.yaml` を新規作成（Track 2 で M12 合格後に有効化）：
  ```yaml
  controller_server:
    ros__parameters:
      FollowPath:
        max_linear_vel: 0.30        # ~10.6 motor rps (1:20, phi180mm)
        max_lateral_accel: 0.28
        max_steer_rate_rad_s: 2.2
        steer_align_tolerance_rad: 0.10
  velocity_smoother:
    ros__parameters:
      max_velocity: [0.30, 0.0, 1.20]
  ```

---

### T1.3 動的障害物回避・高速未知探索・アクティブサス協調

#### 2.1 3段階動的障害物応答（`exact_path_tracker_plugin.cpp` + `bt_lowspeed_replan.xml`）
1. **Stage 1（注意帯: 衝突予測時間 `0.65–1.20 s` またはコスト `180–220`）**: 速度を線形減速（最大50%減速）し、BT へ再計画ヒントを通知。
2. **Stage 2（回避帯: 衝突予測 `0.35–0.65 s`）**: ローカルコストマップの左右クリアランス勾配から安全な横オフセット（最大 `±0.15 m`）を一時バイアスしつつ、BT が即座に `ComputePathToPose` を起動。
3. **Stage 3（緊急停止帯: `< 0.35 s` またはコスト `>= 253`）**: 即時ゼロ速度出力＋コントローラエラー返却 → BT `RecoveryFollowPath` がコストマップを消去せずにまず即時再計画（既存設計を強化）。
- `real_nav2_params.yaml` の `local_costmap.obstacle_layer.scan` に `inf_is_valid: true` を設定し、移動障害物が通過した後の残像（ゴーストセル）を即座にレイトレース消去する。
- `bt_lowspeed_replan.xml` の `RecoveryActions` に `BackUp` 距離の安全クランプ（後方スキャン障害物チェック）と、3回連続失敗時の「一時停止→再スキャン→別角度アプローチ」を明文化。

#### 2.2 未知環境探索の高速化（`umeonigiri_webnav/src/coverage_planner.cpp`）
- フロンティアクラスタ $c$ のスコアを以下で統一：
  $$J(c) = w_{\text{info}} \cdot \text{unknown\_cells}(c) - w_{\text{dist}} \cdot d_{\text{path}}(p_{\text{robot}}, c) - w_{\text{turn}} \cdot |\Delta\theta(c)|$$
- 到達不能だったゴール近傍（半径 `0.40 m`）をブラックリスト（TTL `60 s`）へ登録し、壁際インフレーション内ゴールへの無限リトライを完全根絶。

#### 2.3 アクティブサスペンション協調（`active_suspension_controller_main.cpp`）
- IMU ピッチ/ロール（`> 3°`）および `/cmd_vel` 加減速フィードフォワードを `ActiveSuspensionCore` へ入力し、車体水平維持により LiDAR の床面誤検出とタイヤ接地抜けを防止。
- **R4 制約**: `meister_robot.yaml` の `rocker_bogie_axes` 4軸の物理並びが `★要確認★` の間は、`real_robot.launch.py` の出力ゲインを `suspension_verified:=false` でフェイルクローズ（中立保持）する。

---

## 3. 検証コマンド＆完了定義（DoD）

```bash
cd /home/so/Meister/.worktrees/<topic>/ros
colcon build --packages-select umeonigiri_autonomy umeonigiri_serial_bridge umeonigiri_lidar umeonigiri_webnav
colcon test --packages-select umeonigiri_autonomy umeonigiri_serial_bridge umeonigiri_lidar umeonigiri_webnav
colcon test-result --verbose
# 自動回帰ベンチマーク
cd /home/so/Meister/.worktrees/<topic>
./tools/run_autonomy_bench.sh --all
```

### 実機検証ゲート（`★要確認★` 解消リスト）
- [ ] `serial_io.hpp:74` M5Stack Tab5 IMU Yaw の CCW = 正 符号を実機確認
- [ ] 実機6輪 `/foc/wheel_states` 有効化での 5 m 直進＋90°旋回オドメトリ実測（ドリフト `< 2%`）
- [ ] 実機 STS3235 ステア応答速度（0°→30° 負荷あり到達時間）を実測し `max_steer_rate_rad_s` / `actuator_lag_s` を確定
- [ ] ロッカーボギー4軸の物理並び確定後に `suspension_verified:=true` を検証
