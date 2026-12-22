# Track L: 自動走行 負荷 1/100 化 実装仕様書

> **親計画書**: [00-MASTER-PLAN.md](00-MASTER-PLAN.md)
> **対象**: `ros/src/umeonigiri_autonomy/`, `ros/src/umeonigiri_lidar/`, `ros/src/umeonigiri_serial_bridge/`, `ros/src/umeonigiri_webnav/`
> **達成目標**: 衝突判定セル検査 **1/100**、`ExactPathTracker` `< 15 µs/tick`、`d500_node` `< 150 µs/scan`、Costmap/SLAM/AMCL **1/10–1/20**（静止時 **1/100**）、RK3588 総自律走行 CPU `< 12%`（待機時 `< 1%`）・ホットパス動的確保 **0 回/tick**

---

## 1. 負荷構造の全体診断（どこが CPU を食っているか）

`e52b468` の実ソースから、自動走行の CPU 消費は次の 6 層に集中していることが確定している。

| 層 | 一次情報（`file:line`） | 無駄計算の正体 | 削減ポテンシャル |
| :--- | :--- | :--- | :---: |
| **L1: プロセス/コア配置** | `real_robot.launch.py:217-415` | 17+ ノード全部を単一 `component_container_mt` で A76 (CPU 4-7) に固定。A55 (CPU 0-3) が遊休し、50 Hz 制御と Vision/SLAM/WebUI が同一 Executor で競合 | 遅延ジッタ **1/5–1/10**、A76 余裕 **+40%** |
| **L2: 50 Hz 衝突判定** | `exact_path_tracker_plugin.cpp:495-555` | 自由空間でも毎回 `costmap->getMutex()` をロックし 13 ステップ × ~100 外周点（65,000 回/秒）＋ `hypot/ceil/cos/sin` を実行 | **1/100**（自由空間 `< 2 µs/tick`） |
| **L3: LiDAR 点群処理** | `d500_node.cpp:520-665` | 1 点ごとに `cos/sin/atan2/sqrt` を 6–8 回呼出（`scan_processor.hpp:132` の `DeskewPointSE2CosSin` 未使用） | **1/8–1/10**（`< 150 µs/scan`） |
| **L4: 二重平滑化** | `real_nav2_params.yaml:159-174`, `exact_path_tracker_core.cpp:794-828` | `ExactPathTracker` で既にスルー制限済みなのに `velocity_smoother` が 50 Hz `OPEN_LOOP` で再平滑化 | Smoother CPU **100% 削減** + 位相遅れ **-20 ms** |
| **L5: Costmap & Localization** | `real_nav2_params.yaml:1-46, 178-235`, `real_mapper_params_localization.yaml:27-53` | Global Costmap が 4 Hz・2.5 cm で全域 `/scan` レイトレース＋半径 22 セル膨張を重複実行。SLAM Loc が 5 mm 刻み 6,400 格子を 1.5 cm 移動ごとに全探索。AMCL が 1,500 粒子 × 180 ビーム | **1/10–1/20**（静止時 **1/100**） |
| **L6: 計画/橋渡しヒープ確保** | `shortest_smooth_planner_plugin.cpp:220-237`, `shortest_smooth_planner_core.cpp:767,923,991`, `feedback_publisher.cpp:19-67` | 再計画ごとに全 Costmap `memcpy` + 複数 `std::vector` 確保。購読者 0 でも 100 Hz フィードバック生成・発行 | 動的確保 **0 回/tick**、不要シリアライズ **100% 削減** |

---

## 2. タスク L1: RK3588 big.LITTLE 適正 3 コンテナ分割 & ゼロコピー IPC

### L1.1 現状の不整合解消（`real_robot.launch.py:217-415`）
[docs/perf/orangepi5max-tuning.md](../../../perf/orangepi5max-tuning.md) の設計方針を実装に正しく反映しつつ、Intra-Process ゼロコピー通信の恩恵を最大化する **3 コンテナ構成** へ再編する。

| コンテナ名 | CPU アフィニティ（RK3588） | Executor スレッド数 | 配置ノード | 設計理由 |
| :--- | :---: | :---: | :--- | :--- |
| **`nav_rt_container`** | **Cortex-A76 (CPU 4–6)** | `thread_num: 3`（明示指定） | `controller_server`, `planner_server`, `bt_navigator`, `slam_toolbox` or `amcl`, `map_server`, `map_saver`, `nav_mode_manager`, `lifecycle_manager` | 制御・計画・局所化のみを A76 へ隔離。`controller_server` と `planner_server` / `slam_toolbox` 間の `/plan`・`/tf`・コストマップを Intra-Process ゼロコピー化。**CPU 7 は Vision 推論用に予約** |
| **`io_bridge_container`** | **Cortex-A55 (CPU 0–2)** | `thread_num: 3` | `d500_node`, `umeonigiri_serial_bridge`, `umeonigiri_imu_bridge`, `robot_state_publisher`, `active_suspension_controller` | 高頻度シリアル/IMU/LiDAR I/O を省電力 A55 へ隔離。`d500_node` ⇔ `serial_bridge` ⇔ `imu_bridge` 間の `/odom`・`/imu/data` をゼロコピー化 |
| **`aux_ui_container`** | **Cortex-A55 (CPU 3)** + Vision は CPU 7 + NPU | `thread_num: 2` | `umeonigiri_webnav_workers`, `auto_grasp_node`（`yolo_grasp` は独立コンテナまたは CPU 7 固定） | WebUI HTTP 接続や JSON 整形、画像アノテーションが自律走行の 50 Hz 制御ループを 1 µs もブロックしない完全分離 |

### L1.2 必須確認項目（`★要確認★` 解消）
- `real_robot.launch.py:394` の `behavior_server::BehaviorServer` が ROS 2 Jazzy 環境で `ComposableNode` として実際にロード可能かを `ros2 component types | grep -i behavior` で一次確認する（`navigation.launch.py:130` には非対応と記載あり）。非対応なら standalone `Node`（A55: `little_core_prefix`）へ統一する。
- FastDDS / CycloneDDS の `SHM`（共有メモリ）トランスポートを有効化し、コンテナ間（`io_bridge_container` → `nav_rt_container` の `/scan`, `/odom`, `/cmd_vel`）でのソケットコピーを最小化する。
- `component_container_mt` のデフォルトスレッド数（8 スレッド）をそのまま使わず、ROS パラメータ `thread_num` を明示設定して A76 上のコンテキストスイッチを激減させる。

---

## 3. タスク L2: `EvaluateForwardClearance` 100 倍高速化（65,000 → < 650 セル検査/秒）

**対象ファイル**: `ros/src/umeonigiri_autonomy/src/exact_path_tracker_plugin.cpp:430-560`（R1 準拠で `forward_clearance_checker.hpp/.cpp` へ分離、≤ 220 行）

### L2.1 数学的根拠に基づく Circumradius-Cost 早期枝刈り
- CAD 外形（`real_nav2_params.yaml:186`）: $L_x/2 = 0.394\text{ m}, L_y/2 = 0.224\text{ m}$。
  - 内接半径 $r_{\text{in}} = 0.224\text{ m}$
  - 外接半径 $r_{\text{circ}} = \sqrt{0.394^2 + 0.224^2} = 0.4532\text{ m}$
  - 現行 `inflation_radius = 0.55 m > r_circ = 0.4532 m`
- Nav2 `InflationLayer` のコスト式（$d > r_{\text{in}}$）:
  $$c(d) = \left\lfloor 252 \cdot \exp\left(-k_{\text{scale}} \cdot (d - r_{\text{in}})\right) \right\rfloor$$
  $d = r_{\text{circ}}$ におけるコスト閾値 $c_{\text{circ}}$（`cost_scaling_factor = 8.0` なら $c_{\text{circ}} = \lfloor 252 \cdot e^{-8.0 \times (0.4532 - 0.224)} \rfloor = 40$）に対して、**ロボット中心セルのコストが $c < c_{\text{circ}}$（保守的には $c = 0$ または $c < c_{\text{circ}} - 2$）であれば、矩形フットプリント上のいかなる点も `LETHAL_OBSTACLE`（254）に到達し得ない**（三角不等式による厳密保証）。
  - 注意: `NO_INFORMATION (255)` は別扱いとし、`inflation_radius > r_circ + resolution` が満たされない構成では自動的に外周チェックへフォールバックする安全ガードを入れる。

### L2.2 事前計算テーブル + ロック時間最小化
1. **フットプリント外周サンプルの事前計算**:
   - `footprint` ベクタおよび `resolution` が変化した時だけ、ローカル座標の密サンプル点列 `std::vector<Point2D> footprint_perimeter_samples_` を構築する（ホットループ内の `std::hypot`, `std::ceil`, 除算を **0 回**に削減）。
2. **三角関数の漸化式一本化**:
   - `sim_yaw` に対する `std::cos(sim_yaw)` / `std::sin(sim_yaw)` の毎ステップ呼出を廃止し、開始時 1 回の `cos/sin` から回転行列漸化式（乗算 4 回・加減算 2 回）で更新する。
3. **ステップ幅適応化**:
   - 速度 $v_x = 0.17\text{ m/s}$ のとき `kSimDt = 0.05 s` では 1 ステップわずか `8.5 mm`（1 セル `25 mm` の 1/3！）しか進まず、**同一セルを 3 回連続で重複検査している**。
   - 進行距離ベース（$\Delta s_{\text{check}} = \text{resolution}$、旋回時は $\Delta\theta_{\text{check}} = \text{resolution} / r_{\text{circ}}$）でステップ間隔を決定し、重複セル検査を完全廃止する。
4. **ロック保持時間短縮**:
   - 中心セルの `c < c_safe` 判定だけで 95%+ のステップが即完了するため、`costmap->getMutex()` の保持時間が **~80–150 µs → < 2 µs** へ短縮し、10 Hz Costmap 更新スレッドとの競合が消滅する。

---

## 4. タスク L3: `d500_node` 1 スキャン CPU 1/10 化 & ゼロコピー化

**対象ファイル**: `ros/src/umeonigiri_lidar/src/d500_node.cpp`, `include/umeonigiri_lidar/scan_processor.hpp`

### L3.1 Cartesian 統合変換（三角関数 6–8 回/点 → 0–1 回/点）
現状（`d500_node.cpp:544-605`）では 1 点ごとに：
`Tilt(cos, sin, atan2, sqrt)` → `Deskew(cos, sin, atan2, sqrt)` → `MaskBox(cos, sin)` と最大 **10 回の超越関数**を呼んでいる。

**最適化後**:
1. 固定解像度ビンまたは 0.1° 刻み（3,600 要素、`28 KB` — L1 キャッシュ常駐）の `cos/sin` LUT でビーム単位ベクトル $(u_x, u_y) = (\cos\theta, \sin\theta)$ を `O(1)` 取得。
2. Cartesian 空間で **Tilt 射影** $(x_t, y_t) = r \cdot (r_{00} u_x + r_{01} u_y,\; r_{11} u_y)$ を乗算 4 回で計算（`atan2`/`sqrt` なし）。
3. そのまま Cartesian 空間で **区分線形 LUT による SE(2) Deskew**（Track P2 と統合）を回転行列 1 回＋並進減算 1 回で適用：
   $$\begin{bmatrix} x_d \\ y_d \end{bmatrix} = R(-\Delta\theta_k) \begin{bmatrix} x_t - \Delta x_k \\ y_t - \Delta y_k \end{bmatrix}$$
4. `mask_box_enabled_` の矩形除外判定を**そのまま $(x_d, y_d)$ で比較**（`cos/sin` 不要！）。
5. 最後に生き残った点だけ 1 回だけ `std::atan2(y_d, x_d)` と `std::sqrt(x_d^2 + y_d^2)` を呼んでビン格納。
- **効果**: 1 点あたり超越関数 **10 回 → 2 回（mask 除外点は 0 回）**。500 点スキャン全体で **`< 150 µs/scan`**（10 Hz で **0.15% CPU**）。

### L3.2 ゼロアロケーション & 購読者 0 時スキップ
- `d500_node` で `scan_pub_->get_subscription_count() == 0` 時は Deskew/Speckle 処理をスキップ（シリアル同期のみ維持）。
- `publishScan()` の `scan->ranges = ranges_` コピーを、`std::swap`＋事前確保サイズ維持または `LoanedMessage`（Intra-Process / Iceoryx 対応時）検討。

---

## 5. タスク L4: 二重平滑化廃止 & 50 Hz ホットパス最適化

### L4.1 `ExactPathTracker` 単独完結モード（`velocity_smoother` バイパス）
**根拠（`exact_path_tracker_core.cpp:794-828`）**:
- `ExactPathTrackerCore` は既に `max_linear_accel`, `max_linear_decel`, `max_angular_accel`, `min_turning_radius_m` を厳密に満たす滑らかな `(vx, wz)` を 50 Hz で出力している。
- 下流の `velocity_smoother`（`real_nav2_params.yaml:159-174`）は `OPEN_LOOP` 50 Hz でこれを再サンプリングしており、**純粋な +20 ms 位相遅れと余計な 50 Hz トピック/タイマ CPU** を生んでいる。

**実装仕様**:
- `ExactPathTracker` に `max_linear_jerk` / `max_angular_jerk` 相当の 2 次スムーズクランプ（必要時）を統合し、テレオペ（`umeonigiri_webnav`）のみ別途安全クランプを通す構成にする。
- `real_robot.launch.py` / `navigation.launch.py` に `use_smoother_path:=false`（`ExactPathTracker` 選択時の新既定）を導入し、`controller_server` の `/cmd_vel` を直接 `umeonigiri_serial_bridge` へ Intra-Process / 直接配送する（`rpp` / `mppi` 選択時は従来の `velocity_smoother` を維持）。
- **効果**: `velocity_smoother` の 50 Hz CPU **100% 削減** + 制御位相遅れ **-20 ms**（精度も向上）。

### L4.2 `ExactPathTracker` / `FeedbackPublisher` の購読者ゲートとゼロアロケーション
- `feedback_publisher.cpp:19-67`: `PublishState`（100 Hz）、`PublishArmFeedback`、`PublishSteerFeedback`、`PublishServoHealth` で `pub->get_subscription_count() == 0` のときは `make_unique`・`std::vector` 確保・publish をスキップする（ただし `/esp32/steer_angles` 等を内部消費する場合は購読確認または直接コールバック）。
- `odometry_publisher.cpp:63-116`: 静止判定（$|v_x| < 10^{-4} \land |\omega_z| < 10^{-4}$ かつ 0.5 s 以上継続）中は、`/tf`・`/odom` の発行レートを **50 Hz → 10 Hz**（`transform_tolerance: 0.15 s` に対して安全余裕あり、起動/動き出し即座に 50 Hz 復帰）へ自動スロットリングするオプション `idle_odom_rate_hz` を追加。

---

## 6. タスク L5: Costmap / SLAM / AMCL の計算量桁削減（精度無劣化）

### L5.1 `global_costmap` と `local_costmap` の責務完全分離
**現状の無駄（`real_nav2_params.yaml:178-235`）**:
- `global_costmap` が 2.5 cm 解像度 × 4 Hz で `/scan` を全域レイトレースし、半径 22 セル膨張を毎秒 4 回回している。

**最適化設計**:
1. **`global_costmap`（広域計画用）**:
   - `resolution: 0.05`（5 cm：セル数 **1/4**、インフレーション波及セル数 **1/4**、JPS 探索ノード数 **1/4**、全体で **~1/16** の計算量）。
   - `update_frequency: 1.5`（4.0 Hz → 1.5 Hz）、`publish_frequency: 0.5`。
   - `obstacle_layer.scan` に `inf_is_valid: true` を設定しつつ、`raytrace_max_range: 3.5`, `obstacle_max_range: 3.0` へ適正化。
   - **精度が落ちない理由**: `ShortestSmoothPlanner` は連続座標の G2 5 次ベジェとクリアランス最適化でサブセル経路を生成し、局所回避と精密追従は 2.5 cm の `local_costmap`＋`ExactPathTracker` が担うため、グローバル探索グリッドが 5 cm でも経路精度は劣化しない（S1/S2 ベンチマークで厳密検証する）。
2. **`local_costmap`（精密回避用）**:
   - `resolution: 0.025` を維持（精密さ死守）。
   - `width: 3`, `height: 3`（4×4 m = 25,600 セル → 3×3 m = 14,400 セル：**44% 削減**。最高速 0.30 m/s で衝突判定 1.2 s 先でも 0.36 m、半径 1.5 m で十分）。
   - `inflation_radius: 0.48`（$r_{\text{circ}} = 0.453\text{ m}$ + 1 セル安全余裕：0.55 m からの短縮で膨張面積 **24% 削減**、かつ L2 の Circumradius 早期枝刈り条件 `inflation_radius > r_circ + resolution` を厳密維持）。
   - `update_frequency: 10.0`（走行時）/ **静止時は Nav2 の scan 更新を自動間引き**。`publish_frequency: 1.0`（WebUI/RViz 購読時以外は描画配信を抑制）。
   - `inf_is_valid: true` を必須設定。

### L5.2 `ShortestSmoothPlanner` のコストマップ全コピー排除とワークスペース再利用
**対象**: `shortest_smooth_planner_plugin.cpp:220-237`, `shortest_smooth_planner_core.cpp:767,923,991`
1. `PlannerWorkspace` をプラグイン側メンバ（`thread_local` または mutex 保護メンバー）で保持し、`grid_path`, `dense`, `pruned`, `poly`, `fillets` の全ベクタを `.clear()` 再利用（計画あたりヒープ確保 **0 回**）。
2. `costmap_snapshot` のコピー前に、前回計画と同じゴールかつ前回の `poses` がロック下の生 `char_map` 上で依然として安全（`LineOfSightClear` + コスト許容内）であれば、**`memcpy` 自体をスキップしてキャッシュ経路を O(path_len) で即返却**する（`IsPathValid` 後の不要フルコピーを根絶）。
3. `bt_lowspeed_replan.xml` の `RateController hz="5.0"` を `2.0 Hz`（走行中）へ見直し（緊急時は `ExactPathTracker` の 50 Hz Stage 3 が 20 ms 以内に `NoValidControl` で即時リプランを発火するため、ポーリング周期を下げても反応速度は 1 ms も落ちない）。

### L5.3 SLAM Toolbox & AMCL の計算量 1/10 化
1. **`real_mapper_params_localization.yaml`**（現状：5 mm 刻み × 0.4 m = 6,400 格子を 1.5 cm 移動ごとに全探索）:
   - 6W AS5600 + BMI270 オドメトリ（Track P1）の 10 cm 走行誤差は `< 1 mm` であるため：
     - `correlation_search_space_dimension: 0.20`（0.40 → 0.20 m：探索面積 **1/4**）
     - `correlation_search_space_resolution: 0.01`（0.005 → 0.01 m：格子数さらに **1/4** → **合計 1/16**！サブセル精度は Ceres 非線形最小二乗ファインマッチングが保証）
     - `minimum_travel_distance: 0.05`（0.015 → 0.05 m：更新頻度 **1/3.3**）
     - `minimum_travel_heading: 0.05`（0.015 → 0.05 rad：更新頻度 **1/3.3**）
     - `minimum_time_interval: 0.15`（0.05 → 0.15 s）
   - **乗算効果**: 探索面積 1/4 × 解像度格子 1/4 × 更新頻度 1/3 ≈ **理論 1/48 の相関探索計算量**（Ceres ファイン収束で精度維持、`S1/S2` で局所化誤差無劣化を必ず検証）。
2. **`real_nav2_params.yaml` の AMCL**:
   - `max_particles: 600`（1,500 → 600）、`min_particles: 150`（300 → 150）
   - `max_beams: 72`（180 → 72：5° 間隔で 360° カバー、計算量 **1/2.5**）
   - `update_min_d: 0.06`（0.03 → 0.06 m）、`update_min_a: 0.05`（0.03 → 0.05 rad）
   - **乗算効果**: 粒子数 1/2.5 × ビーム数 1/2.5 × 更新頻度 1/2 ≈ **約 1/12.5 の AMCL CPU**。
3. **静止時ゼロ更新（Idle Gating）**:
   - ロボットが完全静止（`vx == 0, wz == 0` が 1.0 s 継続）の間は SLAM/AMCL とも `minimum_travel_distance/heading` により自動停止する。これに加え、`d500_node` や `local_costmap` が静止中も不要に高頻度更新し続けないよう、待機時（非ナビ中）の CPU が **RK3588 全体 `< 1.0%`** になることを `profile_autonomy_stack.py` で検証する。

---

## 7. Track L 検証マトリクス（完了条件）

| 検証項目 | 計測ツール | 合格基準 |
| :--- | :--- | :--- |
| `EvaluateForwardClearance` 速度 | `bench_autonomy_hotpaths` | 自由空間 `< 2 µs/tick`、セル検査数 **ベースライン比 `<= 1/100`**、衝突検知偽陰性 **0 件**（全角・薄壁テスト） |
| `ExactPathTrackerCore::ComputeVelocity` | `bench_autonomy_hotpaths` | P99 `< 15 µs/tick`、動的メモリ確保 **0 回** |
| `d500_node` スキャン処理 | `bench_scan_processor` | 500 点/スキャン `< 150 µs`、動的メモリ確保 **0 回**（ホットループ） |
| `ShortestSmoothPlanner` | `bench_autonomy_hotpaths` | キャッシュヒット時 `< 50 µs`、新規計画 CPU **ベースライン比 `<= 1/10`** |
| 全体 CPU & スレッド競合 | `profile_autonomy_stack.py` (`S1–S4`) | `cpu_core_sec_per_sim_sec` がベースライン比で大幅削減、非自発的コンテキストスイッチ削減、待機時総 CPU `< 1.0%` |
| 精度無劣化の同時保証 | `run_autonomy_bench.sh --all` | Track P の全精度 KPI（CTE / Goal / Collision=0）を **100% 満たしたまま**負荷削減を達成 |
