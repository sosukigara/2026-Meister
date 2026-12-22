# Track P: 自動走行 精度 100 倍化 実装仕様書

> **親計画書**: [00-MASTER-PLAN.md](00-MASTER-PLAN.md)
> **対象**: `ros/src/umeonigiri_autonomy/`, `ros/src/umeonigiri_serial_bridge/`, `ros/src/umeonigiri_lidar/`, `ros/config/meister_robot.yaml`
> **達成目標**: Sim 定常 CTE P95 `<= 0.5 mm`・ゴール停止 `<= 1.0 mm / 2.0 mrad`・実機 CTE P95 `<= 3.0 mm`・オドメトリドリフト `<= 0.30 %`

---

## 1. 精度劣化の 5 大原因（誤差バジェット分解）

自律走行の総位置誤差 $\sigma_{\text{total}}$ は以下 5 層の二乗和平方根で決まる。1 層だけ改善しても他層が支配項として残るため、**全 5 層を順番に潰す**。

1. **推定層（オドメトリ）**: 実機既定で開ループ（`real_robot.launch.py:84`）、実舵角未反映、異方性共分散未出力、FOC 途絶の診断出力なし。
2. **観測層（LiDAR Deskew）**: `d500_node.cpp:520-585` が 100 ms の 360° スキャン全体を単一スナップショット `(vx, wz)` で補正。加減速・旋回開始時に 1–3 cm の壁スメアが発生し、SLAM/AMCL の局所化精度の上限を固定している。
3. **計画→制御インターフェース層**: `ShortestSmoothPlanner` が解析的 G2 5 次ベジェを生成した直後に 15 mm 離散点列へ変換して解析 $\kappa(s), d\kappa/ds$ を破棄し、`ExactPathTrackerCore::SetPath()`（`:250-308`）が 2 階数値微分で再推定してノイズを増幅。
4. **追従制御・アクチュエータ遅れ層**:
   - `exact_path_tracker_core.cpp:114-147` の `PredictPoseWithLag()` は純遅れのみ仮定し、STS3235 の 1 次遅れ＋角速度上限 $\dot{\delta}_{\max}$ をモデル化していない。
   - `steer_align_tolerance_rad` / `steer_align_timeout_s` はデッドコード（`exact_path_tracker_plugin.cpp:47-101` で ROS パラメータ未宣言、`/esp32/steer_angles` 未購読）。
   - `half_l = 0.5 * 0.6075` が `exact_path_tracker_core.cpp:336` にハードコード（R2 違反）。
5. **終端位置決め・動的回避層**:
   - `exact_path_tracker_core.cpp:665-697` の `terminal_approach` が前進専用のため、10 mm オーバーシュートしただけで 180° 旋回が発生。
   - `exact_path_tracker_plugin.cpp:312-345` が減速・停止のみで回避バイアスと `inf_is_valid: true` 残像消去を欠く。

---

## 2. タスク P1: 推定層（6W 4WS + BMI270 IMU + 実舵角モデル）

### P1.1 実舵角フィードバック統合 & 異方性共分散出力
**対象ファイル**:
- `ros/src/umeonigiri_serial_bridge/include/umeonigiri_serial_bridge/ackermann_imu_odometry.hpp`（545 行 → R1 準拠で `odometry_slip_detector.hpp` へスリップ判定を分離し各 ≤ 300 行）
- `ros/src/umeonigiri_serial_bridge/src/odometry_publisher.cpp`
- `ros/src/umeonigiri_serial_bridge/src/serial_bridge_node.cpp`

**実装仕様**:
1. **実舵角 $\delta_{\text{FL,FR,RL,RR}}$ を用いた 4WS 運動学オドメトリ**:
   - `AckermannImuOdometry::UpdateSteerAnglesRad(const std::array<double, 4>& delta_rad, double now_s)` を追加。
   - `/esp32/steer_angles`（25 Hz、`feedback_publisher.cpp:54`）受信時に 4 輪の実舵角を更新（タイムアウト `> 0.25 s` 時はコマンド舵角の 1 次遅れ推定値へ無衝撃フォールバック）。
   - 各輪の速度ベクトル $\mathbf{v}_i = (v_i \cos\delta_i, v_i \sin\delta_i)$ から最小二乗（加重 6 輪 WLS、スリップ輪重み 0）で車体速度 $(v_x, v_y, \omega_z)$ を推定：
     $$\begin{bmatrix} v_x \\ v_y \\ \omega_z \end{bmatrix} = \arg\min \sum_{i=0}^{5} w_i \left\| \begin{bmatrix} 1 & 0 & -y_i \\ 0 & 1 & x_i \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega_z \end{bmatrix} - \begin{bmatrix} v_i \cos\delta_i \\ v_i \sin\delta_i \end{bmatrix} \right\|^2$$
   - 6×3 設計行列の正規方程式は $3\times 3$ 対称行列のため、Cholesky / 余因子展開で**動的メモリ確保 0・< 0.5 µs** で厳密解が得られる。
   - **利点**: ステア切替過渡期（指令舵角と実舵角がズレている 50–200 ms）の横滑り成分 $v_y$ と旋回半径ズレを正確に捉え、コーナー出口の横ズレを劇的に低減する。
2. **異方性共分散の回転射影（`odometry_publisher.cpp:94-112`）**:
   - 車体座標系の並進分散 $\Sigma_{\text{body}} = \mathrm{diag}(\sigma_x^2, \sigma_y^2)$（進行方向より横方向はスリップ時により大きく膨張）を、現在 Yaw $\theta$ で回転 $R(\theta)\Sigma_{\text{body}}R(\theta)^T$ して `odom->pose.covariance[0,1,6,7]` へ設定する。
   - これにより AMCL / SLAM Toolbox が「並進方向はエンコーダ信頼、横ズレ方向は LiDAR 優先」の最適融合を行える。
3. **FOC フィードバック途絶の明示診断と `drive_profile` 整理**:
   - `OdometryState` に `uint8_t degraded_flags`（`kFocTimeout`, `kImuTimeout`, `kSteerFeedbackMissing`, `kMultiWheelSlip`）を追加し、`SerialBridgeNode` から 2 Hz で `/diagnostics` へ発行。
   - `real_robot.launch.py` で `drive_profile:=foc_production` 選択時に `use_foc_wheel_feedback:=true` と `foc_baud:=460800` が確実に有効化されることを launch テストで検証する。

**単体テスト（`test_odometry.cpp` へ追加）**:
- `WlsSixWheelWithActualSteerCapturesTransientTurn`: 指令舵角 25°・実舵角 10° の過渡状態で、旧モデルより真値 $v_x, \omega_z$ 誤差が 1/5 以下になること。
- `AnisotropicCovarianceRotatesWithYaw`: `yaw = pi/2` で `cov[0]` と `cov[7]` が入れ替わり、`yaw = pi/4` で非対角 `cov[1] == cov[6] != 0` となること。
- `DegradedFlagsReportFocAndSteerTimeout`: 各センサ途絶 0.3 s で対応フラグが立ち、復帰時に自動解除されること。

---

## 3. タスク P2: 観測層（連続時系列補間 SE(2) Deskew & 遅延補正）

### P2.1 Odom/IMU リングバッファによる連続時刻補間 Deskew
**対象ファイル**:
- `ros/src/umeonigiri_lidar/include/umeonigiri_lidar/scan_processor.hpp`
- `ros/src/umeonigiri_lidar/src/d500_node.cpp`（748 行 → `d500_serial_transport.hpp` / `motion_history_buffer.hpp` へ分割し各 ≤ 300 行）

**現状問題（`d500_node.cpp:520-585`）**:
- 100 ms の 1 周スキャン全体に対して最新の単一 `(vx, vy, wz)` しか使っていない。
- `publishScan()`（`:627`）がシリアル RX 完了＋スペックルフィルタ後の `this->now()` をそのまま刻印しており、UART 転送遅延（230400 bps・47 B パケットで約 2–5 ms）とレバーアーム（`lidar_link` ⇔ `base_footprint`）の角速度誘起並進速度 $\mathbf{v}_{\text{lidar}} = \mathbf{v}_{\text{base}} + \boldsymbol{\omega} \times \mathbf{r}_{\text{lidar}}$ の時刻ズレが未補償。

**実装仕様**:
1. **`MotionHistoryBuffer`（固定長 64 要素リングバッファ・ゼロアロケーション）**:
   - `/odom` および `/imu/data` 受信時に `(stamp_ns, vx, vy, wz, roll, pitch)` を格納。
   - 各スキャン点 $k$ の正確な取得時刻 $t_k = t_{\text{scan\_end}} - (1 - f_k) T_{\text{scan}} - \tau_{\text{uart}}$ に対し、スキャン終了時刻 $t_{\text{scan\_end}}$ までの累積相対変位 $(\Delta x_k, \Delta y_k, \Delta \theta_k)$ を**スキャン開始時に 16 分割の区分線形テーブル（Spline/LUT）として 1 回だけ積分**する。
   - 各点では LUT の線形補間（乗算 2 回）のみで正確な変位 $(\Delta x_k, \Delta y_k, \Delta \theta_k)$ を引く（計算コスト増はほぼ 0、加減速・コーナー進入時の壁スメアを **1–3 cm → < 1 mm** へ激減）。
2. **UART 転送遅延パラメータ `serial_latency_ms`（既定 `3.0 ms`、`★要確認★` 実機校正可）**:
   - `scan->header.stamp = scan_end_stamp - serial_latency`。
   - スキャン終了と同期した正確なタイムスタンプにより、1.0 rad/s 旋回時の 5 ms 遅延相当（5 mrad → 5 m 先で 25 mm ズレ！）を解消。

**単体テスト（`test_scan_processor.cpp` へ追加）**:
- `AngularAccelDeskewEliminatesWallSmear`: 100 ms 中に $\omega_z: 0 \to 1.0\text{ rad/s}$ へ線形加速する合成直線壁スキャンで、定速度 deskew 比で壁直線フィッティング残差 RMSE が `<= 1/10` になること。
- `UartLatencyCompensationShiftsStampMonotonically`: `serial_latency_ms` 指定時にスタンプが正確に前倒しされ、エポック 0 未満にアンダーフローしないこと。

---

## 4. タスク P3: 計画層（R1 分割 + 解析曲率伝達 + クリアランス最適化）

### P3.1 `shortest_smooth_planner_core.cpp` (1,580 行) の R1 準拠 4 分割
[01-TRACK-AUTONOMY.md](../2026-12-21-quality-100x/01-TRACK-AUTONOMY.md) の分割設計を引き継ぎ、必ず ≤ 350 行/ファイルへ分割する：
- `planner_grid_utils.cpp`: `SnapToFreeCell`, `LineOfSightClear`, SWAR コスト評価
- `jps_search.cpp`: `PlannerWorkspace`, コスト蓄積型 SWAR JPS 探索
- `g2_fillet_smoother.cpp`: G2 5 次ベジェフィレット生成・衝突検証・解析曲率算出
- `shortest_smooth_planner_core.cpp`: 設定検証・オーケストレーション・パスヒステリシス

### P3.2 解析曲率 $(\kappa, d\kappa/ds)$ の劣化ゼロ伝達 & 軌道最適化
**現状問題**:
- `shortest_smooth_planner_core.cpp:538-588` で 5 次ベジェの解析位置・1 階微分・2 階微分が閉形式で求まるにもかかわらず、`nav_msgs::msg::Path` へ `(x, y, yaw)` しか載せておらず、`ExactPathTrackerCore::SetPath()` が離散点から再微分している。

**実装仕様**:
1. **解析曲率の厳密計算と高密度コーナーサンプリング**:
   - `EvalQuinticBezier` から $(x, y, \dot{x}, \dot{y}, \ddot{x}, \ddot{y}, \dddot{x}, \dddot{y})$ を解析算出し、
     $$\kappa = \frac{\dot{x}\ddot{y} - \dot{y}\ddot{x}}{(\dot{x}^2 + \dot{y}^2)^{3/2}}$$
     および弧長微分 $d\kappa/ds$ を厳密に求める。
   - Nav2 標準 `nav_msgs::msg::Path` の互換性を 100% 維持するため、`Pose2D` の `z` フィールドは触らず（RViz / WebUI 表示破壊防止）、**専用メタデータトピック `/shortest_smooth_planner/path_profile`（`Float64MultiArray`、path stamp + path hash 紐付け・Intra-Process ゼロコピー）** または**曲率適応リサンプリング**（直線部は `0.05 m` で点数削減、コーナーフィレット部は `0.005 m` の超高密度サンプリング）を採用する。
   - **推奨（シンプルかつ完全互換）**:
     1. **第 1 段（必須）**: 曲率適応サンプリング（直線 0.05 m、フィレット曲線部 0.005 m）＋ `SetPath()` 側での Savitzky-Golay 5 点 2 次多項式フィット（数値微分誤差を現行 3 点差分比で 1/10 以下に低減）。
     2. **第 2 段（Intra-Process 直結）**: 同一コンテナ内で `ShortestSmoothPlanner` → `ExactPathTracker` へ `(path_id, s[], kappa[], dk_ds[])` を直接共有し、数値微分を完全ゼロ化（未受信時のみ第 1 段へ自動フォールバック）。
2. **クリアランス勾配に基づくコーナー頂点微調整（Obstacle-aware Apex Shift）**:
   - `safety_cost` 近傍のコーナーで、フィレット半径 $R_{\text{fillet}}$ を最大化できるよう頂点をコスト降下方向へ最大 1–2 セル移動し、4WS の最小旋回半径 $R_{\min} = 0.70\text{ m}$ に対する余裕率と壁クリアランスを両立させる。

---

## 5. タスク P4: 追従制御層（ステア遅れ Smith 予測 + 実舵角整定 + 双方向終端収束）

### P4.1 R1 分割と R2 設定単一化
**対象ファイル**:
- `exact_path_tracker_core.cpp` (838 行) を以下 3 ファイル（各 ≤ 300 行）に分割：
  - `tracker_velocity_profile.cpp`: `SetPath`, 曲率・ステア角速度・ジャーク制約付き前後パス速度プロファイル生成
  - `tracker_kinematics_guard.cpp`: 4WS ステア動特性付き Smith 予測、`Sample*Near`、ステア整定ゲート
  - `exact_path_tracker_core.cpp`: Frenet 横誤差＋積分制御、双方向終端収束状態機械、`ComputeVelocity`
- **R2 違反修正**: `exact_path_tracker_core.cpp:336` のハードコード `0.6075` を削除し、`TrackerConfig::wheelbase_m`（`real_nav2_params.yaml` / `meister_robot.yaml` 由来）へ統一。
- **ROS パラメータ完全露出（`exact_path_tracker_plugin.cpp:47-101`）**:
  - `wheelbase_m`, `max_steer_rate_rad_s`, `steer_align_tolerance_rad`, `steer_align_timeout_s`, `steer_time_constant_s`, `enable_bidirectional_terminal`, `terminal_max_reverse_m` を `declare_parameter` + `on_set_parameters_callback` へ追加。

### P4.2 4WS ステア動特性組み込み型 Smith 予測器
**現状問題（`exact_path_tracker_core.cpp:114-147`）**:
- 履歴指令 `(rec.vx, rec.wz)` が遅れ時間後に瞬間達成される前提で姿勢予測しているが、実機 STS3235 は 1 次遅れ（時定数 $\tau_s \approx 0.04\text{ s}$ `★要確認★`）＋角速度上限 $\dot{\delta}_{\max} \approx 2.2\text{ rad/s}$ を持つため、コーナー入口で予測より外へ膨らみ、出口で内へ切り込む。

**実装仕様**:
1. 制御器内部に実舵角状態 $\hat{\delta}$ を保持（`/esp32/steer_angles` が有効な場合は平均実舵角 $\delta_{\text{meas}} = \frac{1}{4}(\delta_{\text{FL}} + \delta_{\text{FR}} - \delta_{\text{RL}} - \delta_{\text{RR}})$ で毎周期リセット、未受信時は 1 次遅れ＋レート制限モデルで更新）。
2. `PredictPoseWithLag()` 内で、リングバッファ上の各指令に対し実効舵角 $\delta_{k+1} = \delta_k + \mathrm{clamp}\left(\frac{\delta_{\text{cmd},k} - \delta_k}{\tau_s}\Delta t, -\dot{\delta}_{\max}\Delta t, +\dot{\delta}_{\max}\Delta t\right)$ をロールアウトし、実効角速度 $\omega_{z,\text{eff}} = \frac{2 v_x}{L}\tan\delta_k$ で SE(2) 積分する。
3. **ステア先行フィードフォワード（Curvature Preview）**:
   - 舵角指令の遅れ $\tau_s$ を相殺するため、曲率サンプル位置を $s_{\text{ff}} = s + v \cdot (\tau_{\text{lag}} + \tau_s) + d_{\text{lookahead}}$ とし、$d\kappa/ds$ 項のリード補償を 4WS 舵角空間で適用する。

### P4.3 `/esp32/steer_angles` 実舵角整定ゲート（タイヤこじり・過電流根絶）
- 状態遷移時（停止→発進、前進↔その場旋回、前進↔後退、C0 キンクでの大舵角変化 $|\delta_{\text{cmd}} - \delta_{\text{actual}}| > \text{steer\_align\_tolerance\_rad}$）に、**`vx = 0.0` をホールドしつつ目標舵角のみ先行出力**する（`ExactPathTracker` 側で `vx=0, wz` の符号または専用ステアプレアライン指令を保持、`steer_align_timeout_s = 0.6 s` で安全解除）。
- これにより、6W 4WS の最大誤差源である「ステア未完了でのタイヤ引きずりスリップ」を構造的に根絶する。

### P4.4 6W 4WS 前後対称性を活かした双方向マイクロ終端収束（サブミリ停止）
**現状問題（`exact_path_tracker_core.cpp:665-697`）**:
- ゴールまで 10 mm 行き過ぎただけで、現在進行方向に対して後方（$|\Delta\psi| \approx \pi$）となり、180° その場旋回→前進→180° 旋回が発生し、位置決め精度とタイムを破壊する。

**実装仕様**:
- `goal_dist <= 0.15 m` の終端フェーズにおいて、ロボット座標系でのゴール相対誤差 $(e_x, e_y)$ を算出：
  - $e_x < -0.001\text{ m}$ かつ $|e_y| < 0.025\text{ m}$ かつ $|e_{\text{yaw}}| < 0.30\text{ rad}$ の場合、**180° 旋回せずマイクロ後退**（$v_x = \mathrm{clamp}(k_x e_x, -0.05, -0.012)\text{ m/s}$、後退時は符号反転した角速度補正で $e_y \to 0$）を行う。
  - 後退前に `EvaluateForwardClearance()` の後方版（`vx < 0` での 0.20 m 後方衝突確認）を必ず実行し、安全性を担保する。
- `SimpleGoalChecker` および `ExactPathTracker` の許容値を引き締め可能にする：
  - Sim 高精度プロファイル: `goal_xy_tolerance: 0.002 m` / `goal_yaw_tolerance: 0.004 rad`（`SimpleGoalChecker: 0.003 m / 0.005 rad`）
  - 実機プロファイル: `goal_xy_tolerance: 0.005 m` / `goal_yaw_tolerance: 0.010 rad`（`SimpleGoalChecker: 0.008 m / 0.015 rad`、`★要確認★` 実機 D500 ジッタ実測後に最適値確定）

---

## 6. タスク P5: 3 段階動的障害物応答 & ゴースト残像ゼロ化

1. **`local_costmap` / `global_costmap` の `inf_is_valid: true` 化**:
   - `real_nav2_params.yaml:198`, `mapping_nav_params.yaml` の `obstacle_layer.scan` に `inf_is_valid: true` を追加し、移動障害物通過後の残像セルを次スキャンで即座に消去する。
2. **3 段階応答（`exact_path_tracker_plugin.cpp`）**:
   - **Stage 1（`0.65–1.20 s` / cost `180–220`）**: 曲率保存のまま最大 50% スムーズ減速。
   - **Stage 2（`0.35–0.65 s`）**: ローカルコストマップの左右法線方向クリアランス差から安全な横バイアス（最大 `±0.15 m`、1 次フィルタ付き）を付与し、急停止せずに回り込みながら BT リプランへ接続。
   - **Stage 3（`< 0.35 s` / cost `>= 253`）**: 即時ゼロ速度＋`NoValidControl` 返却 → BT `RecoveryFollowPath` がコストマップを消去せず即時再計画。
3. **BT XML 重複解消（R2）**:
   - 内容が完全一致している `bt_lowspeed_replan.xml` と `bt_precision_replan.xml` を 1 本へ統合し、差分パラメータのみ launch から注入する。

---

## 7. Track P 検証マトリクス（完了条件）

| テスト対象 | テスト種別 | 合格条件 |
| :--- | :--- | :--- |
| `test_odometry.cpp` | `colcon test` (gtest) | WLS 実舵角・異方性共分散・劣化フラグ全 PASS |
| `test_scan_processor.cpp` | `colcon test` (gtest) | 角加速度下壁スメア RMSE `<= 1/10`、遅延補償 PASS |
| `test_nav_core.cpp` / `test_nav_plugins.cpp` | `colcon test` (gtest) | R1 分割後全既存テスト PASS + ステア遅れ Smith 予測・整定ゲート・双方向マイクロ終端収束テスト PASS |
| `S1_maze_precision` / `S2_warehouse_long` | `run_autonomy_bench.sh` | Sim CTE P95 `<= 0.5 mm`、Max `<= 2.5 mm`、Goal `<= 1.0 mm / 2.0 mrad`、衝突 0 |
| `S3_dynamic_obstacle` | `run_autonomy_bench.sh` | 5 回連続完走、衝突 0、`min_obstacle_dist >= 0.08 m` |
| `replay_odom_bag.py` | 実機 ROSBAG リプレイ | 実機データ上で旧オドメトリ比ドリフト大幅改善（定量記録） |
