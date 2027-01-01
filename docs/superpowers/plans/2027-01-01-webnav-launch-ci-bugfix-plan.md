# Webnav・Launch・CI 品質ゲート 残存バグ修正計画（2027-01-01）

> 出所: 2027-01-01 の全パッケージ監査（`main` `e85e508` 時点、一次ソース照合＋既存ユニットテスト実行済み）。
> 前回の `2027-01-01-comm-autonomy-math-bugfix-plan.md`（36 件）マージ後に残存する Webnav・Launch・Bridge・CI・リポジトリ衛生のバグおよび構造的課題を網羅する。
> 方針: 1 ブランチ = 1 Phase、`.worktrees/<topic>` で作業し `main` へ `--no-ff` マージで着地（R12 / R13）。物理実測が必要な項目は `★要確認★` で隔離（R4）。

---

## 0. 着手前の確認・設計判断事項

| # | 確認事項 | 選択肢 / 現状の乖離 | 影響項目 |
|---|---|---|---|
| D1 | **WebUI カメラ映像のトークン認証方式** | `MEISTER_WEBUI_TOKEN` 有効時、`<img>` タグは `Authorization` ヘッダを送れない。(a) 短命署名付きクエリトークン or HttpOnly セッション Cookie を導入する、(b) `/api/vision.mjpg` と `/api/vision.jpg` のみ `?token=` 許可（リファラ・ログ露出に注意）のどちらを採用するか | Phase 1 (`W-5`) |
| D2 | **速度上限の単一定義値** | `ros/config/meister_robot.yaml:42` では FOC 定格 12 rps = `0.339 m/s` を正とし、`0.396 m/s`（14 rps）は定格外参考値と明記。Teleop / Gamepad / Gazebo / Nav2 すべてを `0.339 m/s`（または `generated_config.h` 由来）へ統一してよいか | Phase 2 (`L-2`) |
| D3 | **`real_robot.launch.py` の既定コントローラ** | `controller_profile` の既定値は `'mppi'` だが、現状は `mppi_overlay.yaml` を読み込まず `ExactPathTracker` が起動している。`'mppi'` 時は `mppi_overlay.yaml` を適用し、既定値を `'exact'` にするか `'mppi'` のままにするか ★要確認★（実機 CPU 負荷・走行検証要） | Phase 2 (`L-1`) |

---

## 1. 検出バグ・課題総覧（重要度・領域別サマリ）

合計 **15 件**（重複統合済み）。前回計画の 36 件とは重複なし。

| 重要度 | Webnav 安全性・並行性 (`W-*`) | Launch・設定・Bridge (`L-*`) | CI・衛生・構造 (`H-*`) | 合計 |
|---|---|---|---|---|
| **Critical** | 1（`W-1`） | 0 | 0 | **1** |
| **High** | 4（`W-2`〜`W-5`） | 1（`L-1`） | 1（`H-1`） | **6** |
| **Medium** | 2（`W-6`, `W-7`） | 4（`L-2`〜`L-5`） | 0 | **6** |
| **Low** | 0 | 0 | 2（`H-2`, `H-3`） | **2** |
| 計 | **7** | **5** | **3** | **15** |

### 監査時点の既存テスト実行結果（`main` `e85e508`）

- `python3 tools/gen_config.py --check` : PASS
- `bash -n`（`build`, `launch`, `kill.sh`, `launch_arm_gasp.sh`, `launch_vision.sh`, `rviz_remote.sh`, `pwm_servo`, `scripts/setup_orangepi.sh`, `tools/ci_quality_gate.sh`, `tools/run_autonomy_bench.sh`）: ALL OK
- `python3 -m py_compile`（`ros/src`, `scripts`, `tools` 全 `.py`）: PASS
- `pytest tools/tests -q` : 36 passed, 1 skipped
- `pio test -e native` : `main_board` 71/71、`foc_sensorless` 60/60、`foc_rover` 22/22、`m5stack_imu` 28/28 ALL PASSED
- Node v22.22.3 `--test`（`test_webui_unit.mjs`, `test_nlu_eval.mjs`）: 35/35 PASSED
- `python3 ros/src/umeonigiri_webnav/test/audit_ui.py` : 16/16 ゲート PASSED
- ROS 2 実機テスト・Gazebo ベンチマーク: ✗ 未検証（各 Phase 完了時に実行）

---

## 2. Phase 1: Webnav 安全性・並行性・認証修正

- **ブランチ**: `fix/webnav-safety-concurrency-auth`
- **ワークツリー**: `.worktrees/webnav-safety-concurrency-auth`
- **目的**: 終了時 Use-After-Free・デッドロック・スレッド間データ競合・音声緊急停止の安全欠陥・認証時カメラブラックアウトを解消する。

### `W-1` [Critical] `ModeWorker::Stop()` の `shared_node` モード時 Use-After-Free ＆ `SetInitialPose()` デッドロック

- **箇所**:
  - `ros/src/umeonigiri_webnav/src/mode_worker.cpp:54-60, 77-95, 231-237`
  - 呼び出し元: `ros/src/umeonigiri_webnav/src/webnav_component.cpp:129`, `ros/src/umeonigiri_webnav/src/umeonigiri_webnav_server.cpp:99`
- **原因と影響**:
  1. 本番エントリポイント 2 箇所はどちらも共有ノードを渡すため `owns_executor_ == false` であり、`spinner_` は起動されない（`!spinner_.joinable()` が常に真）。しかし `ModeWorker::Stop()` は 79–82 行目で `if (!spinner_.joinable()) { return; }` と早期リターンし、50 ms タイマー `pose_timer_` のキャンセルも `pose_burst_remaining_` のゼロ化も行わない。`ModeWorker` 破棄後も共有ノードの executor が `[this] { PoseBurstTick(); }` を発火し **Use-After-Free / SIGSEGV** を引き起こす。
  2. `SetInitialPose()`（231–237 行目）は `pose_mutex_` を保持したまま `pose_timer_->reset()` を呼ぶ。一方 `PoseBurstTick()` も `pose_mutex_` を取得するため、rclcpp タイマー内部ロックと **AB-BA デッドロック** を起こしうる（`teleop_worker.cpp:175` ではロック外で `reset()` するよう対処済み）。
  3. 副次問題: 54–56 行目のサービス名が相対名（`"get_mode"`, `"switch_to_localization"`, `"switch_to_mapping"`）なのに対し、57–60 行目は絶対名（`"/map_saver/save_map"`, `"/initialpose"`）で不統一。ネームスペース付与時にモード切替が失敗する。
- **修正方針**:
  - `Stop()` で `spinner_.joinable()` の有無に関わらず必ず `pose_timer_->cancel()`、`pose_burst_remaining_ = 0`（ロック下）、および `pose_timer_.reset()` を実行してから `owns_executor_` 分岐へ進む。
  - `SetInitialPose()` で `pose_mutex_` を解放した後に `pose_timer_->reset()` を呼ぶ。
  - サービス名を絶対名（またはノードのパラメータ設定）に統一する。
- **回帰テスト**:
  - `shared_node` 構成で `ModeWorker` を生成 → `SetInitialPose()` → `Stop()` → 破棄し、共有 executor を 200 ms 以上 spin してもクラッシュ・コールバック発火しない GTest を追加。

### `W-2` [High] `ManualArmController::OnJointState()` の非ロックデータ競合

- **箇所**: `ros/src/umeonigiri_webnav/src/manual_arm_controller.cpp:141-168`（特に 143, 145 行目）
- **原因と影響**:
  - `OnJointState()` が `std::lock_guard<std::mutex> lock(mutex_)`（160 行目）を取得する **前** に、メンバ変数 `joints_` と `gripper_m_` を直接コピーしている。HTTP リクエストスレッドが `mutex_` 下でこれらを読み書きするのと並行するため、C++ メモリモデル上のデータ競合（UB）が発生する。
  - さらに 159 行目で 4 軸すべて揃った場合のみ更新するため、そもそも `joints_` の事前コピー自体が不要。
- **修正方針**:
  - ローカル変数（`std::array<double, 4> next_joints{}; double next_gripper = 0.0; bool has_gripper = false;`）にメッセージからパースした後、`mutex_` を取得して更新する（またはロック取得後に現在値を参照する）。
- **回帰テスト**:
  - `OnJointState()` と HTTP 状態取得・指令書き込みを複数スレッドで高頻度並列実行するテスト（可能なら TSan 有効ビルド）で競合ゼロを確認。

### `W-3` [High] `CommandWorker` の音声・テキスト `emergency_stop` が `/estop` ラッチ・FOC 停止を行わない

- **箇所**:
  - `ros/src/umeonigiri_webnav/src/command_worker.cpp:461-484`
  - `ros/src/umeonigiri_webnav/src/command_routes.cpp:16-82`
  - `ros/src/umeonigiri_webnav/src/webnav_component.cpp:109-127`
  - `ros/src/umeonigiri_webnav/src/umeonigiri_webnav_server.cpp:80-98`
- **原因と影響**:
  - `/api/command` に `action == "emergency_stop"` が届くと、`CommandWorker::Execute()` は `nav_sink_` のキャンセルと 3 回のゼロ Twist 送出（`PublishZeroBurst()`）だけを行い、UI に `"緊急停止しました"` と返答する。
  - `EstopSink::Engage()`（`/estop=true` ラッチ ＋ `/foc/stop` 呼び出し）を呼ばないため、ハードウェア E-STOP が掛からず、テレオペ・ゲームパッド・アーム指令による即再起動を防げない。安全機能としての期待挙動と大きく乖離している。
- **修正方針**:
  - `CommandWorker` にオプショナル（本番では必須注入）の `EstopSink*` を渡し、`action == "emergency_stop"` 時に `estop_sink_->Engage("voice_or_text_command")` を最優先で実行してから `nav_sink_` キャンセルとゼロバーストを行う。
  - `Engage()` が失敗した場合は UI 応答にも失敗ステータスを明示し、成功したように偽装しない。
- **回帰テスト**:
  - モック `EstopSink` を使った `CommandWorker` 単体テストで、`emergency_stop` 実行時に `Engage()` が 1 回以上呼ばれること、および `Engage()` 失敗時のエラー応答を検証。

### `W-4` [High] `EstopWorker::Stop()` の `shared_ptr` 非ロックリセット競合

- **箇所**: `ros/src/umeonigiri_webnav/src/estop_worker.cpp:49-55, 57-77, 79-103, 130-156`
- **原因と影響**:
  - `Stop()` が `mutex_` を取得せずに `estop_pub_.reset()`, `foc_arm_client_.reset()`, `foc_stop_client_.reset()` を実行する。一方、`Status()` / `Engage()` / `Release()` / `FocArm()` / `FocStop()` は HTTP スレッドから `mutex_` 下（または一部ロック外）でこれらを読み出している。同一 `std::shared_ptr` インスタンスへの並行 read/write は未定義動作（クラッシュ要因）。
- **修正方針**:
  - `Stop()` 内で `mutex_` を取得し、メンバ `shared_ptr` をローカル変数へ `std::move` してロック解放後に破棄する。
  - 各メンバ関数でもロック下で `shared_ptr` をローカルコピーしてから ROS publish / service call を行う。
- **回帰テスト**:
  - HTTP 呼び出し相当のスレッドと `Stop()` を同時に走らせる単体テストを追加し、クラッシュ・例外がないことを確認。

### `W-5` [High] `MEISTER_WEBUI_TOKEN` 有効時にカメラ映像 `<img src>` が 401 でブラックアウト

- **箇所**:
  - `ros/src/umeonigiri_webnav/src/http_app.cpp:134-144`
  - `ros/src/umeonigiri_webnav/webui/js/vision_panel.js:7, 77`
  - `ros/src/umeonigiri_webnav/webui/js/vision_debug.js:371`
- **原因と影響**:
  - `http_app.cpp:136-143` は `MEISTER_WEBUI_TOKEN` 設定時、すべての `GET /api/*` に対して `Authorization: Bearer <token>` ヘッダを要求する。
  - `api.js:95-96` の `fetch()` 呼び出し（`/api/map.png` 等）は Bearer ヘッダを付与するが、ブラウザの `<img src="/api/vision.mjpg?t=...">` やスナップショット `<img src="/api/vision.jpg?...">` はカスタム HTTP ヘッダを送れないため全件 401 Unauthorized となり、トークン保護を有効にするとカメラ映像が一切映らない。
- **修正方針**（D1 決定後）:
  - 推奨案 (a): 認証済みクライアントが取得できる `HttpOnly; SameSite=Strict` セッション Cookie（例: `POST /api/auth/session` で Bearer 検証後に発行）を `http_app.cpp` の認証ミドルウェアで受理するようにし、`<img src>` が自動で認証通過できるようにする。
  - 代替案 (b): 映像エンドポイント限定で短命トークンをクエリ受理する（長期静的トークンの直接クエリ露出は避ける）。
- **回帰テスト**:
  - `MEISTER_WEBUI_TOKEN` を設定した HTTP テストで、未認証 `GET /api/vision.mjpg` が 401 を返すこと、認証済みセッション（または短命トークン）で 200 を返すことを確認。

### `W-6` [Medium] `umeonigiri_webnav_server.cpp` 終了時の `rosbag_worker.Stop()` 呼び出し漏れ

- **箇所**: `ros/src/umeonigiri_webnav/src/umeonigiri_webnav_server.cpp:160-169`（対比: `webnav_component.cpp:215-217`）
- **原因と影響**:
  - スタンドアロンサーバの `rclcpp::on_shutdown` コールバックで `rosbag_worker.Stop()` が呼ばれていない。録画中に `SIGINT` / `SIGTERM` を受けると `ros2 bag record` 子プロセスが正常終了（`SIGINT` 送信・メタデータフラッシュ）されず、MCAP / SQLite3 バッグが破損したり孤立プロセスが残る。
- **修正方針**:
  - `umeonigiri_webnav_server.cpp` の `on_shutdown` ハンドラに `rosbag_worker.Stop();` を追加し、`webnav_component.cpp` と停止順序を揃える。
- **回帰テスト**:
  - シャットダウン経路のコード監査および録画開始 → `SIGINT` で `metadata.yaml` が正常生成され孤立プロセスが残らないことを確認。

### `W-7` [Medium] `TeleopWorker::StopDrive()` が停止済みタイマーを起こさずゼロバーストを送出しない

- **箇所**: `ros/src/umeonigiri_webnav/src/teleop_worker.cpp:188-197`
- **原因と影響**:
  - `StopDrive()` は `watchdog_zero_ticks_ = kWatchdogZeroBursts` をセットするが、タイマーが既に `cancel()` 状態にある場合に `reset()` しないため、意図したゼロ速度バーストが発行されないケースがある（単発のゼロ送出後に停止・あるいはパケット落ち時の冗長停止が効かない）。
- **修正方針**:
  - `StopDrive()` で即座にゼロ Twist を 1 回発行するか、ロック解放後にタイマーがキャンセル済みなら `reset()` して確実に `kWatchdogZeroBursts` 回送出した後に再キャンセルする。
- **回帰テスト**:
  - `TeleopWorker` 単体テストで、アイドル状態および走行状態それぞれから `StopDrive()` を呼び、期待回数のゼロ Twist が発行されることを検証。

---

## 3. Phase 2: Launch・設定単一定義・ブリッジ整合性修正

- **ブランチ**: `fix/launch-config-bridge-consistency`
- **ワークツリー**: `.worktrees/launch-config-bridge-consistency`
- **目的**: Launch 引数と実際の起動パラメータの乖離、速度上限の多重定義、リモート RViz 接続性、カメラ光学フレーム、IMU 飽和時共分散の不整合を解消する。

### `L-1` [High] `real_robot.launch.py` で `controller_profile:=mppi` 指定時も `mppi_overlay.yaml` が読み込まれない

- **箇所**:
  - `ros/src/umeonigiri_autonomy/launch/real_robot.launch.py:94-96, 233-234, 281, 558, 625-627`
  - `ros/src/umeonigiri_autonomy/config/real_nav2_params.yaml:96-97`
  - `ros/src/umeonigiri_autonomy/config/mppi_overlay.yaml:1-13`
- **原因と影響**:
  - `controller_profile` 引数のデフォルトは `'mppi'` であり、説明文も Ackermann MPPI と RPP の切替を謳っている。
  - しかし 625 行目の `controller_server` パラメータは `[nav2_params_file]`（`ExactPathTracker`）のみを渡しており、`mppi_overlay.yaml` を一度もロードしていない。さらに `make_nav_rt_container(..., rpp)` の引数 `rpp` が関数内で未使用。結果として `controller_profile:=mppi` を指定しても静かに `ExactPathTracker` が起動し続ける。
- **修正方針**（D3 決定後）:
  - `controller_profile` の値（例: `'exact'`, `'mppi'`, `'rpp'`）に応じて `controller_server` に渡すオーバーレイ YAML（`mppi_overlay.yaml` / `rpp_lowspeed_overlay.yaml`）を明示的に切替える。
  - 未使用引数 `rpp` を整理し、サポート外の `controller_profile` 値には起動時エラーを出す。
- **回帰テスト**:
  - Launch 構造検証用 pytest を追加し、`controller_profile:=mppi` / `rpp` / `exact` それぞれで `controller_server` の `parameters` リストに期待する YAML ファイルが含まれることを検証。実機走行時の CPU 負荷と追従挙動は `★要確認★`。

### `L-2` [Medium] 旧速度上限 `0.396 m/s` の残存（`meister_robot.yaml` 定格 `0.339 m/s` と乖離）

- **箇所**:
  - `ros/src/umeonigiri_webnav/include/umeonigiri_webnav/teleop_worker.hpp:24-25`（`0.396`）
  - `ros/src/umeonigiri_webnav/src/gamepad_worker.cpp:13-14`（`0.396`）
  - `ros/src/umeonigiri_webnav/webui/index.html:419`（`max="0.396"`）
  - `ros/src/umeonigiri_autonomy/config/nav2_params.yaml:88, 167-168`（`0.396`）
  - `ros/src/umeonigiri_description/config/nav2_params.yaml:113, 379`（`0.396`）
  - `ros/src/umeonigiri_autonomy/src/chassis_4ws_gazebo_bridge_main.cpp:56-57, 319`（`0.396`）
  - `ros/src/umeonigiri_autonomy/include/umeonigiri_autonomy/chassis_4ws_kinematics.hpp:61`（`0.396`）
  - `ros/src/umeonigiri_autonomy/launch/simulation.launch.py:219`（`0.396`）
  - 正本: `ros/config/meister_robot.yaml:42`（12 rps = `339 mm/s` = `0.339 m/s`）、`foc_bridge_node.cpp:59`（`0.339`）
- **原因と影響**:
  - `AGENTS.md` R2（単一定義源）に違反。WebUI スライダーやテレオペで `0.34–0.396 m/s` を指令しても FOC ブリッジ側で `0.339 m/s` に飽和し、シミュレーションと実機の最高速度・加減速特性が一致しない。
- **修正方針**（D2 決定後）:
  - 上記すべての箇所を `0.339`（C++ 側は可能な限り `generated_config.h` の定数参照）に統一し、関連ユニットテスト（`test_foc_bridge_core.cpp`, `test_odometry.cpp`, `test_chassis_4ws_kinematics.cpp`）のコメント・期待値も整合させる。
- **回帰テスト**:
  - `tools/tests/` に `meister_robot.yaml` の最大速度と WebUI / Nav2 / C++ ヘッダ値が一致することを検査するテストを追加。

### `L-3` [Medium] `launch_arm_gasp.sh` / `launch_vision.sh` の `LOCALHOST` 固定と `rviz_remote.sh` の `ROS_DOMAIN_ID` 非整合

- **箇所**:
  - `launch_arm_gasp.sh:117`（`export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`）
  - `launch_vision.sh:56`（`export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`）
  - `rviz_remote.sh:8`（`DOMAIN="${MEISTER_ROS_DOMAIN_ID:-5}"`）
  - 対比: `launch:174, 184`, `kill.sh:6`, `AGENTS.md:147`, `docs/code-map.md:221`
- **原因と影響**:
  - `launch` は `MEISTER_DISCOVERY_RANGE:-SUBNET` でリモート RViz を許容する設計になったが、`launch_arm_gasp.sh` と `launch_vision.sh` は `LOCALHOST` 固定のまま残っており、アーム把持やビジョン単体起動時にリモート PC の `rviz_remote.sh` からトピックが見えない。
  - また `rviz_remote.sh:8` は `MEISTER_ROS_DOMAIN_ID` のみを参照して `ROS_DOMAIN_ID` を無視する一方、他スクリプトは `ROS_DOMAIN_ID:-5` を参照しており環境変数の運用が分裂している。`AGENTS.md:147` と `docs/code-map.md:221` の記述も旧 `LOCALHOST` のまま。
- **修正方針**:
  - `launch_arm_gasp.sh` と `launch_vision.sh` を `export ROS_AUTOMATIC_DISCOVERY_RANGE="${MEISTER_DISCOVERY_RANGE:-SUBNET}"` に揃える。
  - `rviz_remote.sh` は `MEISTER_ROS_DOMAIN_ID` を優先しつつ未設定時は `${ROS_DOMAIN_ID:-5}` へフォールバックするか、コメント・ヘルプに仕様を明記して統一する。
  - `AGENTS.md` / `docs/code-map.md` の該当行を更新する。
- **回帰テスト**:
  - `bash -n` および `MEISTER_DISCOVERY_RANGE` 上書き時の環境変数出力チェック。

### `L-4` [Medium] `PcCameraNode` のデフォルト `frame_id` 誤り＆ `CaptureLoop()` の終了条件欠落

- **箇所**: `ros/src/umeonigiri_vision/src/pc_camera_node.cpp:41, 107, 167`
- **原因と影響**:
  - デフォルト `frame_id` が `"camera_link"` になっており、REP-103 準拠の光学フレーム `"camera_optical_frame"`（Z 前方・X 右・Y 下）ではない。カメラ座標系から 3D 逆投影・TF 変換すると 90° 回転ずれが発生する。
  - `CaptureLoop()` が `while (running_)` のみで回り `rclcpp::ok()` を確認していないため、`rclcpp::shutdown()` 後に `publish()` を呼んで例外・終了遅延を起こしうる。
- **修正方針**:
  - デフォルト `frame_id` を `"camera_optical_frame"` に変更（launch 側で明示指定している場合は整合確認）。
  - `CaptureLoop()` のループ条件を `while (running_.load() && rclcpp::ok())` に変更し、`publish()` 前にも `rclcpp::ok()` を確認する。
- **回帰テスト**:
  - `umeonigiri_vision` のビルド・既存テスト実行、およびパラメータデフォルト値確認。

### `L-5` [Medium] `ImuBridgeNode` のセンサー飽和 (`kClamped`) 時に `orientation_covariance[8]` が緩和されない

- **箇所**: `ros/src/umeonigiri_serial_bridge/src/imu_bridge_node.cpp:69, 147-170`
- **原因と影響**:
  - M5Stack IMU から `kClamped` フラグが立ってジャイロ／加速度が飽和している際、`angular_velocity_covariance` と `linear_acceleration_covariance` は `1e3` に引き上げて EKF での重みを下げている。
  - しかしヨー角積分を含む `orientation_covariance[8]` は通常値の `0.002` のまま据え置かれるため、飽和中にドリフト・破損した方位角を EKF が高信頼で取り込んでしまい、姿勢推定が大きく破綻する。
- **修正方針**:
  - `clamped == true` のとき `orientation_covariance[0]`, `[4]`, `[8]`（少なくともヨー `[8]`）も `1e3`（または飽和用の大共分散）へ引き上げる。
- **回帰テスト**:
  - `umeonigiri_serial_bridge` の IMU ブリッジ単体テストに `kClamped` 時の `orientation_covariance[8] >= 1e3` アサーションを追加。

---

## 4. Phase 3: CI 品質ゲート・リポジトリ衛生・技術負債整理

- **ブランチ**: `fix/ci-gate-and-repo-hygiene`
- **ワークツリー**: `.worktrees/ci-gate-and-repo-hygiene`
- **目的**: CI ゲートが実際に ROS 2 テストと WebUI テストを実行できるように直し、誤記・重複コード・旧パッケージ残骸を清掃する。

### `H-1` [High] `tools/ci_quality_gate.sh` の `BUILD_TESTING=OFF` ビルドと非ログインシェル `node` PATH 欠落

- **箇所**:
  - `tools/ci_quality_gate.sh:144-149`
  - 対比: `build:7, 27-29`, `AGENTS.md:62-64`
- **原因と影響**:
  1. 145 行目が `./build` をそのまま呼んでいるが、`build` スクリプトはデフォルト `BUILD_TESTING=OFF` でビルドする。そのため直後の 146 行目 `colcon test` はテストバイナリを新規ビルドできず、クリーンビルドでは 0 件通過、既存環境では古いテストバイナリを実行し続ける。
  2. 148 行目が裸の `node --test` を呼んでいるが、本機では Node が nvm 管理（`~/.nvm/versions/node/...`）であり非ログイン・非対話シェルでは `node` が PATH に存在せず（`which node` 失敗）、CI スクリプトが途中で落ちる。
- **修正方針**:
  - `ci_quality_gate.sh:145` を `./build --test`（または `BUILD_TESTING=ON` を渡す `build` オプション）に変更する。
  - `node` が PATH に無い場合は `$NVM_DIR/nvm.sh`（既定 `~/.nvm/nvm.sh`）を読み込むか、インストール済み最新 nvm Node バイナリを解決するヘルパーを `ci_quality_gate.sh` に追加する。
- **回帰テスト**:
  - 非対話 `bash -c 'tools/ci_quality_gate.sh'` でステップ 1〜5（Firmware / ROS 2 テストビルド＆実行 / pytest / WebUI Node テスト）が完走することを確認。

### `H-2` [Low] 設定ファイル誤記・重複 NLU 資産・旧ビルド残骸の整理

- **箇所**:
  - `ros/config/meister_robot.yaml:138`: `shoulder_yaw_sts3215: 1  # 肩位置角。四:Parallel 軸に含めていない`（旧サーボ名 `sts3215` ＋文字化け `四:Parallel`）
  - `tools/voice_cmd_proto/js/nlu.js`（815 行）vs `ros/src/umeonigiri_webnav/webui/js/nlu/nlu.js`（874 行）: 同一用途の NLU コードが 2 箇所に分岐し保守負債化
  - ローカル作業ディレクトリの未追跡残骸: `ros/build/{meister_serial_bridge,meister_vision,meister_web_nav,ros2_autonomous_nav}`（2026-11-19 の旧リネーム前パッケージ残骸、`colcon test-result --all` に 294 件の旧結果を混入させている）および `firmware/foc_test/.pio/`（2026-12-02 統合済み残骸）
- **修正方針**:
  - `meister_robot.yaml:138` のキー名（参照元を全検索した上で安全なら）または少なくともコメントの誤記・文字化けを修正。
  - `tools/voice_cmd_proto/js/nlu.js` を `webui/js/nlu/nlu.js` の参照（または非推奨アーカイブ化）に一本化。
  - ローカル残骸ディレクトリを削除し、`build` スクリプトまたはドキュメントに旧パッケージ清掃手順を明記。

### `H-3` [Low] `AGENTS.md` R1 超過の巨大ファイル（>450 行）段階的分割ロードマップ

- **現状（上位 10 ファイル）**:
  - `ros/src/umeonigiri_vision/src/auto_grasp_node.cpp`（2866 行）
  - `ros/src/umeonigiri_vision/src/yolo_grasp_node.cpp`（2082 行）
  - `firmware/foc_sensorless/src/sl_drive.cpp`（1765 行）
  - `tools/meister_fast_build.cpp`（1420 行）
  - `ros/src/umeonigiri_webnav/webui/js/app.js`（1292 行）
  - `ros/src/umeonigiri_vision/include/umeonigiri_vision/grasp_core.hpp`（1134 行）
  - `ros/src/umeonigiri_webnav/webui/js/map_view.js`（1030 行）
  - `ros/src/umeonigiri_serial_bridge/src/foc_bridge_core.cpp`（1021 行）
  - `ros/src/umeonigiri_vision/src/rknn_yolo.cpp`（1010 行）
  - `ros/src/umeonigiri_webnav/src/command_worker.cpp`（901 行）
- **方針**:
  - バグ修正ブランチには混ぜず、各モジュールへ機能追加・修正を入れる際に責務単位（例: `command_worker.cpp` はパーサ／アクション実行／テレメトリ応答へ分離）で段階的に 450 行以下へ分割する。

---

## 5. 共通検証ゲート（各 Phase マージ前必須）

1. `python3 tools/gen_config.py --check`
2. `tools/ci_quality_gate.sh --fast`（全ファイル文字化け・P11・設定整合チェック）
3. 対象領域のユニットテスト実行:
   - ROS 2 C++: `./build --test` → `cd ros && colcon test --packages-select <対象> && colcon test-result --verbose`
   - WebUI: `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs` ＋ `python3 ros/src/umeonigiri_webnav/test/audit_ui.py`
   - Python: `pytest tools/tests`
4. `git diff main...HEAD` の自己レビュー（R6）および実機必須項目（D3 `controller_profile:=mppi` 走行、`W-3` 音声 E-STOP 実機遮断、`W-5` トークン有効時の実ブラウザ映像確認）の `★要確認★` 実施。
