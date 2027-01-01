# 通信・自動走行アルゴリズム・計算 バグ修正計画（2027-01-01）

> 出所: 2027-01-01 の静的コード監査（4 領域並列、一次ソース照合済み）。**ビルド・テスト・実機検証は未実施（✗ 未検証）**。
> 基準コミット: `main` (`ccf6fcc`)。各項目の `file:line` は監査時点のもの。着手時に再確認すること（R5/R10）。
> 方針: 1 ブランチ = 1 Phase、`.worktrees/<topic>` で作業し `main` への merge で着地（R12/R13）。物理値は推測で埋めず `★要確認★` で隔離（R4）。

---

## 0. 着手前の決定事項（ユーザー確認待ち）

| # | 決定事項 | 選択肢 / 現状の乖離 | 影響項目 |
|---|---|---|---|
| D1 | **J2 肩サーボの実可動上限** | プロトコル/YAML `kMaxShoulder = 1800`（`+90.0°`） vs `arm_ik_4dof.hpp:29` / URDF `1.85 rad`（`+106.0°`）。どちらを正として単一定義化するか | Phase 5 (`M-6`) |
| D2 | **グリッパー全開角** | YAML `meister_robot.yaml:73` / `generated_config.h:41` / `frames.cpp:44` は `1800`（`180.0°`） vs `arm.h:24` / `arm.cpp` / `feedback.cpp` は `kOpenTenths = 600`（`60.0°`）ハードコード | Phase 5 (`C-13`) |
| D3 | **`foc_sensorless` の片輪ゼロ速度時ポリシー** | `foc_bridge_core.cpp:747` は `(abs(m0) >= 0.01) \|\| (abs(m1) >= 0.01)` で `arm=1` を送信するのに対し、`foc_sensorless/src/main.cpp:331` は `fabsf(m0) < 0.01f \|\| fabsf(m1) < 0.01f` で車軸ごと両輪停止する。急旋回時の内輪ゼロ速度を許容して他輪駆動するか、車軸ごと停止を維持するか | Phase 1 (`C-10`) |

---

## 1. 検出バグ総覧（重要度・領域別サマリ）

合計 **36 件**（重複統合済み）。件数内訳は以下の通り。

| 重要度 | 通信・安全制御 (`C-*`) | 自動走行アルゴリズム (`A-*`) | 計算・座標変換・推定 (`M-*`) | 合計 |
|---|---|---|---|---|
| **Critical** | 4（C-1, C-2, C-3, C-4） | 0 | 1（M-1） | **5** |
| **High** | 5（C-5, C-6, C-7, C-8, C-9） | 6（A-1〜A-6） | 8（M-2〜M-9） | **19** |
| **Medium** | 4（C-10, C-11, C-12, C-13） | 5（A-7〜A-11） | 1（M-10 (a)–(d) 統合） | **10** |
| **Low** | 1（C-14） | 1（A-12） | 0（M-10 (e) として整理） | **2** |
| 計 | **14** | **12** | **10** | **36** |

### 領域別インデックス

- **A. 通信・安全制御（Firmware ↔ ROS 2 Bridge）**
  - `C-1` [Critical] `foc_sensorless` が `'R'` ロール問い合わせに無応答（ASCII 時 `#CAL_OK` 接頭辞欠落も併発）
  - `C-2` [Critical] `foc_sensorless` `SlDrive::clearFault()` が `fault_code_` をクリアせず復帰不能（一部経路で `fault_code_` 未設定）
  - `C-3` [Critical] `SerialBridgeNode` の E-STOP 解除と 100 Hz `kFbState` 受信の競合による即再ラッチ
  - `C-4` [Critical] `main_board` `PwmServoChannel::setAngleTenths()` が初回指令で ~667 µs の下限逸脱パルスを出力＆ランプ幅スケール誤り
  - `C-5` [High] `main_board` `Arm::holdSafeState()` が鮮度切れキャッシュ角へ急移動＋バックオフ中軸の読み出し空振り
  - `C-6` [High] `main_board` で起動時に 1 台でも未準備 (`!ready_`) バスサーボがあると E-STOP が解除不能
  - `C-7` [High] `foc_sensorless` バイナリテレメトリで `resync_telem_pending_` 未クリア（全 6 輪が永続 40% 減速）
  - `C-8` [High] `m5stack_imu` `M5.In_I2C` の FreeRTOS タスク間競合＆30 Hz 描画スロットル破綻
  - `C-9` [High] `SerialBridgeNode` で外部 IMU 有効時もメイン基板 BNO055 (`kFbImu`) が同一 `ImuFusionState` へ混在
  - `C-10` [Medium] `foc_sensorless` プロトコル残欠陥（`kCmdDualVel` 停止閾値、`kCmdCalib` `ch_mask`/Ack、`ibus_ma` M1 未加算、`kFbFaultEvent` 固定値）
  - `C-11` [Medium] `main_board` `StsBus::ping()` の半二重 TX エコー誤認
  - `C-12` [Medium] `ImuFusionState::UpdateImuReport()` が `kFbImu` の `pitch_tenths` / `roll_tenths` を破棄
  - `C-13` [Medium] `meister_robot.yaml` / `generated_config.h` / `meister_config.h` / 各 FW 間の設定・値域不整合
  - `C-14` [Low] `SerialBridgeNode::OnWatchdog()` の `static_cast<uint32_t>(now_s * 1000.0)` 稼働 49.7 日超 UB

- **B. 自動走行アルゴリズム（`umeonigiri_autonomy` / Nav2 / 4WS 追従）**
  - `A-1` [High] `ForwardClearanceChecker::UpdateDerived()` の早期枝刈り安全距離不足による LETHAL 角衝突見逃し
  - `A-2` [High] `ForwardClearanceChecker::Configure()` 解像度変更時の再サンプリング自己比較による早期リターン＆`< 2` 点時半径クリア漏れ
  - `A-3` [High] `ExactPathTrackerCore::SteeringAlignHold` と `min_turning_radius_m`・4WS 超信地・`prev_vx_`/`cmd_history_` の矛盾
  - `A-4` [High] `SlewAndClampCommand()` で後退時の最小旋回半径クランプが `std::max(0.0, vx_cmd)` により `wz` を強制 0 化
  - `A-5` [High] `ExactPathTracker` の高コスト減速 × `0.015 m/s` デッドバンド停止によるゴール手前デッドロック
  - `A-6` [High] `ExactPathTracker` の `/esp32/steer_angles` 平均式が 4WS 超信地（X 字）で恒等的に 0 に相殺
  - `A-7` [Medium] 終端微後退時の前方クリアランス検査時間 `4.0 s` 膨張による誤衝突アボート
  - `A-8` [Medium] `ShortestSmoothPlanner::createPlan()` がスナップ後座標をキャッシュキーに保存し毎回ミス＆汚染
  - `A-9` [Medium] GoalChecker ナッジの `0.5 * goal_xy_tolerance` ハードコード＆`TryGoalYawAlignment()` の最小旋回半径違反
  - `A-10` [Medium] Nav2 YAML 設定不整合（`mppi_overlay.yaml` の `model_dt` / `controller_frequency` / 許容誤差、`behavior_server` の Jazzy パラメータ名・`global_frame`）
  - `A-11` [Medium] `waypoint_follower_main.cpp` の Ctrl+C 時に `rclcpp::ok()` が既に `false` でキャンセル未送信
  - `A-12` [Low] `nav_mode_manager_main.cpp` の `mode_` データ競合＆起動時地図ロード失敗残留、`ExactPathTracker` 舵角鮮度の負時間ガード欠落

- **C. 計算・座標変換・推定（オドメトリ / サーボ / アーム IK / LiDAR / Vision / URDF）**
  - `M-1` [Critical] ハイブリッド量子化 RKNN で `RknnYolo::DecodeScaleFloat()` が INT8 `score_sum` 飽和ガードをバイパス
  - `M-2` [High] `AckermannImuOdometry::Step()` ステア推定フォールバックで停止時 ±30° 張り付き＆低速その場旋回で符号反転
  - `M-3` [High] `feetech::CenteredStepsToTenthsUnwrapped()` が 0°/360° 境界 2 回目読み取りで `0 ↔ 3599` 振動
  - `M-4` [High] `umeonigiri_lidar` `detail::CosSinDeg()` の `>= 1080°` ラップ欠陥＆非有限入力での LUT 配列外アクセス (SIGSEGV)
  - `M-5` [High] `D500SensorSync` の IMU コールバックによる速度履歴汚染＆`deskew_enabled=false` 時の不要アクティブ化
  - `M-6` [High] J2 肩サーボのプロトコル上限 (`1800` = +90°) と IK/URDF 上限 (`1.85 rad` = +106°) の不整合と `/joint_states` 乖離
  - `M-7` [High] `arm_ik_4dof.hpp` 背面折り返し×非垂直ピッチでのピッチ符号二重反転＆`j2` `wrap_angle_pi()` 欠落
  - `M-8` [High] `yolo_grasp_node` の `coord_width`/`coord_height` 既定 `640x360` 強制スケーリング＆`YoloGraspComponent::Initialize()` 再試行時 `ParameterAlreadyDeclaredException`
  - `M-9` [High] `RknnFastSam::DetectBoxes` の NHWC/NCHW レイアウト矛盾・出力サイズ/`scale` 未検証・`stride_y` 欠落
  - `M-10` [Medium/Low] (a) `auto_grasp_node` 旧 `scan_u/v/joints` 残存＆`grasp_core` 4-DOF 旋回方位合わせ逆効果、(b) `d500_node` `time_increment` 180° 位相ずれ＆`pending_points_` 無制限増加、(c) `chassis.xacro` 実機 `rocker_right_joint` `<mimic multiplier="-1.0">` 逆符号、(d) `arm_camera.xacro` / `camera.xacro` 光学フレーム欠落＆`auto_grasp.launch.py` `frame_id` 不整合、(e) `multi_object_tracker` / `grasp_pose_smoother` / `auto_grasp_node` E-STOP 状態上書き

---

## 2. フェーズ別修正計画

実機安全・起動不能に直結する順（Phase 1 → 2 → 3 → 4 → 5）に 5 つの独立ブランチへ分割する。**Phase 1・2 完了までは実機へ 12 V 駆動電源を投入しない。**

---

### Phase 1: 実機安全・ファームウェア致命傷の修正

- **ブランチ**: `fix/firmware-safety-and-foc-proto`
- **worktree**: `.worktrees/firmware-safety-and-foc-proto`
- **着手順序の根拠**: DS 150 kg サーボ暴走（C-4）、`foc_sensorless` アーム不能・フォールト復帰不能（C-1, C-2, C-7）、E-STOP 解除不能（C-6）、アーム急旋回（C-5）、IMU I2C 競合（C-8）を最優先で除去するため。
- **事前確認**: D3（片輪ゼロ速度時ポリシー）

| ID | 重要度 | 対象 `file:line` | 発生メカニズム・影響 | 具体的な修正内容 | 追加する回帰テスト |
|---|---|---|---|---|---|
| C-1 | Critical | `firmware/foc_sensorless/src/main.cpp:235-237`, `firmware/foc_sensorless/src/sl_drive.cpp:736`（対向 `foc_bridge_core.cpp:365-416, 421, 506`） | `'R'` が抵抗設定専用で引数なし `"R\n"` に無応答のため `/foc/arm` が必ず `#ROLE` タイムアウト＆E-STOP 化。ASCII 時 `#CAL_OK` の `#M<ch>` 接頭辞欠落で 8 s タイムアウト | `main.cpp` の `case 'R':` で `!has_arg` 時に `#ROLE <kRoleName>\n` を返答（必要に応じ `sl_proto` ロール応答フレーム追加を検討）。`calibrateCurrentSense()` でデュアル時は `#M<ch> CAL_OK` / `#M<ch> CAL_FAIL` を出力 | `foc_sensorless` ホスト/実機で `"R\n"` → `#ROLE` 応答、ASCII キャリブレーション応答形式テスト |
| C-2 | Critical | `firmware/foc_sensorless/src/sl_drive.cpp:782-808, 918-923, 1710-1718`, `firmware/foc_sensorless/src/main.cpp:391-396, 473, 524, 593-625`（対向 `foc_bridge_core.cpp:838-843`） | `clearFault()` が `fault_code_` と `last_out_.state` をクリアせず、100 Hz `kFbDualState` で古い非ゼロ `fault_code` を送り続け再フォールト＆E-STOP 再ラッチ。`emergencyStop()` やステートマシン FAULT 遷移でも `fault_code_` 未設定 | `clearFault()` で `fault_code_ = sl_proto::kFaultNone;` と `last_out_.state = sl_ctrl::DriveState::IDLE;` を設定。`emergencyStop(reason, fault_code)` 化し、ステートマシン FAULT 遷移含め全経路で対応 `FaultCode` を設定 | `SlDrive` 単体テスト（過電流/外部停止 → `fault_code_` 非ゼロ → `clearFault()` → `fault_code_ == kFaultNone` ＆ `state == IDLE`） |
| C-4 | Critical | `firmware/main_board/src/hal/pwm_servo.cpp:72-96` | 50 Hz/16 bit で有効範囲は `3277..6554` ticks（1000..2000 µs）なのに `maxDuty=65535` 基準で `0` からランプするため初回が `duty=2184`（約 666.5 µs）となり下限ストッパ強打・単発固着。連続時も 20 ms で `maxStep=4369 > 3277` で 300 ms ランプ無効 | ランプ幅の基準を `maxPulseDuty - minPulseDuty` に変更。初回 `!has_duty_` は `0 µs` からランプせず有効範囲内の `targetDuty` を直接出力（または安全初期角から有効範囲内のみで周期ランプ） | native テスト（初回出力が必ず `minPulseDuty..maxPulseDuty` 内、20 ms 間隔ステップが 300 ms ランプ幅通りになること） |
| C-5 | High | `firmware/main_board/src/arm.cpp:218-240, 286-292`, `firmware/main_board/src/hal/bus_servo.cpp:154-157` | `holdSafeState()` が `lastFeedbackMs_` 未検証で古い `lastFeedbackTenths_` を再指令し急旋回リスク。バックオフ中は `readPresentPos()` が即 `false` を返し 3 回空振り | `holdSafeState()` に `lastFeedbackMs_` 鮮度判定（`<= kFeedbackStaleMs`）を追加し鮮度切れ時は目標書込みせず保持。フェイルセーフ時の `holdPresentPosition()` は ID バックオフをバイパス | 鮮度切れキャッシュ時に `setAngleTenths()` が呼ばれないテスト、バックオフ中も安全読み出しが試行されるテスト |
| C-6 | High | `firmware/main_board/src/hal/bus_servo.cpp:454-462`, `firmware/main_board/src/command_dispatch.cpp:74-79, 153-166` | 起動時に 12 V 未投入等で 1 台でも `!ready_` だと E-STOP 解除時の `enableTorqueAtPresentPos()` が常に `false` でロールバックし永久解除不能 | `enableTorqueAtPresentPos()` で `!ready_` 時に `begin()`（現在角読出し→GoalPos→トルク ON）を再試行し成功時は復帰 | `!ready_` → バス復旧 → `enableTorqueAtPresentPos()` 成功のモックテスト |
| C-7 | High | `firmware/foc_sensorless/src/sl_drive.cpp:1007, 1691-1709, 1732-1733`（対向 `foc_bridge_core.cpp:615-618, 851-853, 943`） | バイナリ `fillBinaryTelemetry()` が `resync_telem_pending_` をクリアせず、`st_flags` bit3 (`0x08`) が立ち続け全 6 輪が永続 40% 減速固定 | バイナリフレーム送信成功後に `resync_telem_pending_` をクリアするメソッドを呼ぶ（または非 `const` 化） | RESYNC 発生後、1 フレーム送信で次フレームの `0x08` フラグが落ちるテスト |
| C-8 | High | `firmware/m5stack_imu/src/main.cpp:113-114, 171-176, 233-255` | Core 1 高優先度 `ImuTask` (priority 3, 2 ms) が `loop()` の `M5.update()` (`Touch.update()` → `M5.In_I2C`) をロックなしでプリエンプト。`g_sample_dirty.exchange(false) \|\| need_draw` が 500 Hz で常時真になり 33 ms 描画制限が無効 | `M5.In_I2C` を共有ミューテックスで排他保護（タッチ不要なら `M5.update()` 自体を削除）。描画条件を `if (need_draw)` 側でゲートし描画時のみ `g_sample_dirty` を消費 | 実機長時間稼働での I2C エラーカウンタ確認・描画 Hz 測定（`★要確認★`） |
| C-10 | Medium | `firmware/foc_sensorless/src/main.cpp:310-342, 400-425, 596-604`, `firmware/foc_sensorless/src/sl_drive.cpp:745-749, 1710-1718`（対向 `foc_bridge_core.cpp:747`） | (a) `kCmdDualVel` 停止閾値（`0.01 rps` vs `0.5 rad/s`）および片輪ゼロ時の車軸停止仕様が非対称、(b) `kCmdCalib` の `ch_mask` 無視・`kFbCalibAck` 未実装、`ibus_ma` M1 未加算、`kFbFaultEvent` 固定ダミー値 | D3 決定に基づき `main.cpp`・`sl_drive.cpp`・`foc_bridge_core.cpp` の閾値・片輪ゼロ挙動を統一。`kCmdCalib` で `mask & 0x01/0x02` を処理し `EncodeCalibAck` 返送、`ibus_ma` に `drive0+drive1` 合算、`sendFaultEvent` に実測 `peak_ma`/`vin_mv` 格納 | `sl_proto` フレームの `ch_mask` / `ibus_ma` 合算 / `FaultEvent` 実測値テスト |
| C-11 | Medium | `firmware/main_board/src/hal/bus_servo.cpp:305-326` | `ping()` に TX エコー除外がなく、ノイズで照合がずれると自身の PING フレームを正常応答 (`true`)＋`kErrVoltage` と誤認 | `st.error == feetech::kInstPing` のエコー除外（または `echoDone` 後のフレームのみ受理）を追加 | `test_bus_protocol` にノイズ混入 PING エコー拒否ケースを追加 |
| M-3 | High | `firmware/main_board/include/hal/feetech_sts_registers.h:194-223` | `range=[0, 3600]` で 1 回目に `rangeMinTenths (0)` を返すと 2 回目の `prevTenths > rangeMinTenths` (`0 > 0`) が偽となり `3599` へジャンプし、`0 ↔ 3599 ↔ 3600` で振動 | 境界クランプ条件から `prevTenths > rangeMinTenths` と `prevTenths < rangeMaxTenths` を削除 | `test_bus_protocol` に `steps=4095` 連続読み取り・`steps=0` 往復の非振動テストを追加 |

**Phase 1 固有の検証コマンド**
```bash
(cd firmware/main_board && pio test -e native && pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart)
(cd firmware/foc_sensorless && pio run)
(cd firmware/m5stack_imu && pio run)
# 実機接続後（★要確認★）
ros2 run umeonigiri_serial_bridge umeonigiri_comm_check --port /dev/ttyUSB0
```

---

### Phase 2: シリアルブリッジ・オドメトリ・E-STOP 同期の修正

- **ブランチ**: `fix/serial-bridge-estop-odom`
- **worktree**: `.worktrees/serial-bridge-estop-odom`
- **着手順序の根拠**: Phase 1 の FW 安全修正と対になる PC 側 E-STOP 同期（C-3）およびオドメトリ破綻（C-9, M-2）を解消し、上位の自動走行（Phase 3）に正しい自己位置・安全状態を供給するため。

| ID | 重要度 | 対象 `file:line` | 発生メカニズム・影響 | 具体的な修正内容 | 追加する回帰テスト |
|---|---|---|---|---|---|
| C-3 | Critical | `ros/src/umeonigiri_serial_bridge/src/serial_bridge_node.cpp:302-313, 549-564, 697-700`（対向 `command_dispatch.cpp:136-162`） | `/estop=false` 送信後、ESP32 のトルク復帰完了前に届いた直前 100 Hz `kFbState (estopReason!=0)` で `RxLoop` が即 `LatchEstop()` を再発火。書込み成功だけで `estop_board_state_=0` にするため基板側ロールバックも未検知 | 解除送信フレームの `seq` を保持し、`fb.last_rx_seq` が当該 `seq` 以降を反映する（またはタイムアウトする）まで旧 `fb.EstopActive()` による再ラッチを抑止。反映後の `fb.EstopActive()` で基板真状態を確定 | gtest: 解除送信直後の旧 `kFbState` 受信で再ラッチしないこと、新 `seq` でも `EstopActive()` なら再ラッチ（ロールバック検知）すること |
| C-9 | High | `ros/src/umeonigiri_serial_bridge/src/serial_bridge_node.cpp:171-175, 234-262, 713-717`, `ros/src/umeonigiri_serial_bridge/include/umeonigiri_serial_bridge/odometry_imu_fusion.hpp:26-91` | `enable_m5_imu=true` でも `MSTE_ENABLE_IMU=1` の `kFbImu` (BNO055) が無条件で `odometry_->UpdateImuReport()` に入り、基準方位の異なる 2 つの IMU が `last_raw_yaw` を交互に上書き | 外部 IMU が有効かつ fresh な間は、`RxLoop` の `kFbImu` を `odometry_->UpdateImuReport()` に流さず `PublishImu()` のみ実施 | gtest: 外部 IMU fresh 中に `kFbImu` が混入してもオドメトリ方位・角速度が乱れないこと |
| C-12 | Medium | `ros/src/umeonigiri_serial_bridge/include/umeonigiri_serial_bridge/odometry_imu_fusion.hpp:26-37`, `ros/src/umeonigiri_serial_bridge/src/feedback.cpp:28-38` | `UpdateImuReport()` が `pitch_tenths` / `roll_tenths` を `NaN` として捨てており、BNO055 経路で坂道の `std::cos(imu_.pitch_rad)` 水平投影補正が効かない | `imu.pitch_tenths * kTenthsDegToRad` と `imu.roll_tenths * kTenthsDegToRad` を `UpdateSample()` へ渡す | gtest: 非ゼロ `pitch_tenths` の `ImuReport` で `imu_.pitch_rad` が更新され水平投影が効くこと |
| C-14 | Low | `ros/src/umeonigiri_serial_bridge/src/serial_bridge_node.cpp:568-573` | 稼働 49.7 日（`2^32 ms`）超で `double` → `uint32_t` 直接変換が C++ UB となり固定値張り付きリスク | `std::chrono::duration_cast<std::chrono::milliseconds>(steady_clock::now().time_since_epoch()).count()` の整数下位 32 bit を切り出す | 既存 watchdog テスト＋境界確認 |
| M-2 | High | `ros/src/umeonigiri_serial_bridge/include/umeonigiri_serial_bridge/ackermann_imu_odometry.hpp:149-172` | `!steer_fresh` で停止時 (`vx=0, wz=0`) に `fabs(denom) < 1e-3` が真となり `copysign(max_steer, 0.0*wx)` が ±30° 張り付き。低速その場旋回でも左輪の符号が反転 | `|vx_ref| < 1e-4 && |wz_ref| < 1e-4` は `target = 0.0`。その場旋回 (`|vx_ref| < 1e-3 && |wz_ref| >= 1e-6`) は `kinematics.cpp` と同じく `-std::atan(wx / wy)` を使用 | gtest: `!steer_fresh` 停止時に全輪推定舵角 `0.0` 維持、低速その場旋回時に FL 負 / RL 正の符号一致 |

**Phase 2 固有の検証コマンド**
```bash
BUILD_TESTING=ON ./build && (cd ros && colcon test --packages-select umeonigiri_serial_bridge && colcon test-result --verbose)
```

---

### Phase 3: 自動走行アルゴリズム・Nav2 プラグインの修正

- **ブランチ**: `fix/autonomy-clearance-and-tracker`
- **worktree**: `.worktrees/autonomy-clearance-and-tracker`
- **着手順序の根拠**: 衝突見逃し（A-1, A-2）、後退時制御喪失（A-4）、ゴール手前デッドロック（A-5）、4WS 舵角誤認識（A-3, A-6）、Nav2 設定不整合（A-10）をまとめて解消するため。

| ID | 重要度 | 対象 `file:line` | 発生メカニズム・影響 | 具体的な修正内容 | 追加する回帰テスト |
|---|---|---|---|---|---|
| A-1 | High | `ros/src/umeonigiri_autonomy/src/forward_clearance_checker.cpp:15, 88-105` | 早期枝刈り安全距離が半セル対角線 1 個分（`0.7071 * res`）しかなく、`real_nav2_params.yaml`（閾値 30 > 28）や `mapping_nav_params.yaml`（17 > 15）でフットプリント角の LETHAL 衝突を見逃す | `d_safe = circumradius_ + M_SQRT2 * resolution_`、`geometry_valid` も `inflation_radius_ > circumradius_ + M_SQRT2 * resolution_`（安全余裕込み）へ修正 | gtest: `real_nav2_params.yaml` / `mapping_nav_params.yaml` 幾何で角接触 LETHAL セルを誤枝刈りせず検出すること |
| A-2 | High | `ros/src/umeonigiri_autonomy/src/forward_clearance_checker.cpp:29-66` | `Configure()` が自身の `footprint_` を `SetFootprint()` に渡すため同値チェックで即リターンし解像度変更時に `perimeter_` が再生成されない。`< 2` 点時に半径も未クリア | `RebuildPerimeter()` を分離して `Configure()` から直接呼び、`footprint_.size() < 2` で `circumradius_ = 0.0; inscribed_radius_ = 0.0;` にリセット | gtest: 粗→細の `resolution` 変更で `perimeter_` 点数が増えること、1 点設定で `prune_enabled_` が無効化されること |
| A-3 | High | `ros/src/umeonigiri_autonomy/src/exact_path_tracker_core.cpp:273-282`, `tracker_steer_gate.cpp:15-56`, `tracker_kinematics_guard.cpp:244-252`, `config/real_nav2_params.yaml:100, 119` | `real_nav2_params.yaml` で `steer_align_timeout_s: 0.6` 有効だが、停止発進時の `target_vx=0` が `SlewAndClampCommand` に `wz=0` まで潰され 0.6 s 無効停止。事後 `cmd.vx=0.0` 上書きが `prev_vx_`/`cmd_history_` と乖離、`Reset()` で `steer_aligning_` 未初期化 | `real_nav2_params.yaml` でも `steer_align_timeout_s: 0.0` へ統一。事後 `cmd.vx` 上書きを廃止し `prev_vx_`/`cmd_history_` と整合させ、`Reset()` で `steer_aligning_` / `steer_align_timer_s_` を初期化 | gtest: `Reset()` 後に `steer_aligning_` がクリアされること、`cmd.vx` と履歴値が一致すること |
| A-4 | High | `ros/src/umeonigiri_autonomy/src/tracker_kinematics_guard.cpp:244-252` | 後退中 (`vx_cmd < 0`) の最小旋回半径クランプが `std::max(0.0, vx_cmd)` のため `max_wz_radius = 0` となり角速度補正が強制 0 化 | `std::max(0.0, vx_cmd)` を `std::abs(vx_cmd)` に修正 | gtest: `vx_cmd = -0.03`, `min_turning_radius_m = 0.70` で非ゼロ `wz_cmd` が保持されること |
| A-5 | High | `ros/src/umeonigiri_autonomy/src/exact_path_tracker_plugin.cpp:354-365` | 高コスト減速で `vx * scale < 0.015` となると `(0, 0)` に落ち、ゴールがインフレーション帯内にあると `progress_checker` タイムアウトまで永久停止 | `!clearance.blocked` の減速時は `0.0` に落とさず、4WS ピボット閾値（`0.01`）超の最小走行速度 `std::copysign(0.015, cmd.vx)` を保持し曲率比に合わせて `cmd.wz` も維持 | gtest: 高コスト減速下で `cmd.vx = 0.020 * 0.72` が 0 にならず `0.015` 以上で維持されること |
| A-6 | High | `ros/src/umeonigiri_autonomy/src/exact_path_tracker_plugin.cpp:131-145`, `tracker_steer_gate.cpp:30-38` | `0.25 * (fl + fr - rl - rr)` は 4WS 超信地（`-α, +α, +α, -α`）で恒等的に `0.0` に相殺され直進と区別不能 | 4 輪個別配列 `[fl, fr, rl, rr]` を保持し、目標各輪角との最大誤差で評価（またはアッカーマン成分とピボット成分 `0.25 * (-fl + fr + rl - rr)` を分離） | gtest: X 字操舵入力が直進 `0.0` と区別されること |
| A-7 | Medium | `ros/src/umeonigiri_autonomy/src/exact_path_tracker_plugin.cpp:475-479` | 終端微後退時に `check_time = 4.0 s` へ膨張し、微少 `wz` が大角度（約 69°）スイープとして誤衝突アボート | 後退スイープ時の角速度積分を `collision_check_time_s_` 以内に抑えるか、後方 0.20 m の安全確認を直進ロールアウトとして分離評価 | gtest: 壁近傍の微後退 + 微少 `wz` で過剰旋回誤ブロックしないこと |
| A-8 | Medium | `ros/src/umeonigiri_autonomy/src/shortest_smooth_planner_plugin.cpp:188, 241, 255-270` | スナップ後座標 `res.poses.back()` を `entry.goal` に保存するため障害物近傍ゴールで毎回キャッシュミス＆汚染 | `entry.goal` には要求ゴール `goal_pt` を保存 | gtest: 5 cm 以上スナップする同一ゴールで 2 回目がキャッシュヒットすること |
| A-9 | Medium | `ros/src/umeonigiri_autonomy/src/exact_path_tracker_plugin.cpp:297-325`, `tracker_kinematics_guard.cpp:158-167` | GoalChecker ナッジが `0.5 * goal_xy_tolerance` ハードコードでデッドロック／誤回頭。`TryGoalYawAlignment()` が `min_turning_radius_m` を無視して `vx_cmd > 0` と過大 `wz_cmd` を同時出力 | `goal_checker->getTolerances()` で実 `xy_goal_tolerance` を参照し `gdist > pose_tol.position.x` のみ並進ナッジ。`TryGoalYawAlignment()` でも `SlewAndClampCommand` 相当の半径クランプを適用 | gtest: `TryGoalYawAlignment()` 遷移直後に `|wz_cmd| <= |vx_cmd| / min_turning_radius_m` を満たすこと |
| A-10 | Medium | `ros/src/umeonigiri_autonomy/config/mppi_overlay.yaml:8`, `real_nav2_params.yaml:155-169`, `mapping_nav_params.yaml:133-147`, `nav2_params.yaml:131-145` | `mppi_overlay.yaml` で `model_dt: 0.04` に対し `controller_frequency: 50.0`（周期 0.02 s）＆許容誤差厳しすぎ。3 YAML の `behavior_server` が Humble 時代の無効キー名かつ `global_frame: odom` | `mppi_overlay.yaml` に `controller_frequency: 25.0`（または `model_dt: 0.02`）と MPPI 向けゴール許容誤差を追加。3 YAML の `behavior_server` を Jazzy 形式（`local_costmap_topic`, `global_costmap_topic`, `local_footprint_topic`, `global_footprint_topic`, `local_frame: odom`, `global_frame: map`）へ修正 | YAML ロード／パラメータ名検証テスト |
| A-11 | Medium | `ros/src/umeonigiri_autonomy/src/waypoint_follower_main.cpp:71-80` | 既定 SIGINT ハンドラが先に `rclcpp::shutdown()` を呼ぶため、75 行目の `rclcpp::ok()` が常に `false` でキャンセル未送信のまま自律走行継続 | `InitOptions::shutdown_on_signal = false` と自前シグナルフラグで待機ループを抜け、`async_cancel_goal` 完了後に `rclcpp::shutdown()` | コード/手動 SIGINT でのキャンセル送信確認 |
| A-12 | Low | `ros/src/umeonigiri_autonomy/src/nav_mode_manager_main.cpp:78-107, 367`, `exact_path_tracker_plugin.cpp:264` | `get_mode` がロックなしで非アトミック `mode_` を参照、起動時地図ロード失敗で `map_server` ACTIVE 残留＆誤モード公開。舵角鮮度判定に `age >= 0.0` ガード欠落 | `mode_` を `std::atomic<NavMode>` 化またはロック保護。起動失敗時は `EnsureDeactivated` 後に成功時のみ `PublishMode()`。舵角鮮度に `age >= 0.0 && age <= 0.25` を追加 | 負の経過時間での舵角タイムアウト扱いテスト、並列 `get_mode` 安全性確認 |

**Phase 3 固有の検証コマンド**
```bash
BUILD_TESTING=ON ./build && (cd ros && colcon test --packages-select umeonigiri_autonomy && colcon test-result --verbose)
```

---

### Phase 4: LiDAR・Vision 計算と座標変換の修正

- **ブランチ**: `fix/lidar-vision-math`
- **worktree**: `.worktrees/lidar-vision-math`
- **着手順序の根拠**: ハイブリッド量子化モデルの検出欠落（M-1）、LiDAR での SIGSEGV リスク（M-4）、スキャンデスキュ履歴汚染（M-5）、BBox 座標破綻（M-8）を解消するため。

| ID | 重要度 | 対象 `file:line` | 発生メカニズム・影響 | 具体的な修正内容 | 追加する回帰テスト |
|---|---|---|---|---|---|
| M-1 | Critical | `ros/src/umeonigiri_vision/src/rknn_yolo.cpp:273-290, 498-520`（裏付け `tools/rknn/convert_yolov8.py:62-63`, `rknn_score_sum_guard.hpp:10-29`） | `QueryShapes()` が元 INT8 の `score_sum` を `is_float=true` に上書きするが `want_float=1` でも INT8 量子化上限を超えない。`DecodeScaleFloat()` が `CanPruneWithScoreSum()` を呼ばず飽和スケールの全検出が 0 件化 | `OutputTensor` に `bool originally_quantized` を追加し、`DecodeScaleFloat()` でも `score_sum->originally_quantized` なら `CanPruneWithScoreSum()` が `true` の場合のみ `use_score_sum` を有効化 | gtest: 飽和 `score_sum` を持つ hybrid テンソルで `DecodeScaleFloat()` が検出を落とさないこと |
| M-4 | High | `ros/src/umeonigiri_lidar/include/umeonigiri_lidar/point_transform.hpp:40-62, 105-110, 198-203`, `d500_node_config.hpp:97` | `deg >= 1080°` は `360` を 2 回しか引かず `0°` に潰れる。`NaN` 入力時は `static_cast<int>(NaN)` → 負添字で LUT 範囲外アクセス (SIGSEGV) | `CosSinDeg()` 先頭で `!std::isfinite(deg)` ガード、`a >= 720.0` で `std::fmod(a, 360.0)`、`i0 = std::clamp(static_cast<int>(t), 0, 3599)`。`AddPoint`/`AddPendingPoint` でも非有限角を早期 return | gtest: `deg = 1080, 1170, -720, NaN, ±Inf` で境界外参照せず正しい値／スキップとなること |
| M-5 | High | `ros/src/umeonigiri_lidar/include/umeonigiri_lidar/d500_sensor_sync.hpp:64-66, 97-111`, `ros/src/umeonigiri_lidar/src/d500_node.cpp:166-177` | `BuildDeskewTable()` が使わない IMU 時刻に `ActiveOdomVelocity()` を紐付けて `history_` へ push し、時間逆転・ゼロ速度スパイク・リングバッファ半減を引き起こす。`deskew_enabled=false` でも `BuildDeskewTable()` を呼び静止高速パスを潰す | `imu_sub_` から `history_.Push()` を削除（姿勢履歴が必要なら別バッファへ分離）。`d500_node.cpp:173` を `if (filter_cfg_.deskew_enabled)` で囲む | gtest: IMU 受信のみでは速度履歴が汚染されないこと、`deskew_enabled=false` で `table.active == false` |
| M-8 | High | `ros/src/umeonigiri_vision/src/yolo_grasp_node.cpp:1723-1727, 1897-1960, 2016-2046`（呼出元 `vision_node_common.py:29-40`, `auto_grasp.launch.py:157-179`） | (a) `coord_width`/`coord_height` 既定 `640x360` で 320x240 トピック入力が `(2.0x, 1.5x)` スケーリングされ把持座標破綻。(b) `YoloGraspComponent::Initialize()` 再試行時に `declare_parameter` が `ParameterAlreadyDeclaredException` で永久復旧不能 | `use_topic_input=true` 時（または全体既定）の `coord_width`/`coord_height` を `0` に統一（launch でも明示）。`declare_or_get_parameter` ヘルパ導入（または Component 側で一度だけ宣言） | 320x240 入力時の等倍 BBox 確認、初期化例外後の再試行成功確認 |
| M-9 | High | `ros/src/umeonigiri_vision/src/rknn_fastsam_boxes.cpp:42-53, 120-161, 198-203` | `TensorHW()` が NHWC を許容する一方アクセスは NCHW 固定で境界外読み取り。`outputs.size` 下限と `scale` 有限正値チェック欠落。Y 座標に X 軸 `stride` を流用 | `cls_attr.fmt == RKNN_TENSOR_NCHW && reg_attr.fmt == RKNN_TENSOR_NCHW` を検証、`outputs[idx].size` 下限・`std::isfinite(scale) && scale > 0` 検証、`stride_y = input_h_ / map_h` を独立計算 | gtest: NHWC/サイズ不足/無効 `scale` を安全に `false` 拒否、非正方形入力で Y 座標一致 |
| M-10 (b) | Medium | `ros/src/umeonigiri_lidar/src/d500_node.cpp:144-154, 181-201` | `clockwise=false && !deskew_enabled` で `time_increment` の時刻位相が 180° ずれ中央で不連続ジャンプ。スキャンラップ不発生時に `pending_points_` が無制限増加し OOM | `[-π, +π)` 配列時は `time_increment = 0.0f` とする（またはラップ境界を 180° に揃える）。`pending_points_` に上限（例: `std::max<size_t>(bins_ * 4, 4096)`）を設け超過時は警告して `resetScan()` | ラップ非発生連続投入時のメモリ上限テスト |
| M-10 (e) | Low | `ros/src/umeonigiri_vision/include/umeonigiri_vision/multi_object_tracker.hpp:73-78`, `grasp_pose_smoother.hpp:100-104` | `SetHighScoreThreshold()` が `low_spawn_thres` を連動クランプしない。`alpha < 0.15` で角度平滑化ゲインの速度適応方向が逆転 | `low_spawn_thres = std::min(low_spawn_thres, high_score_thres)`。`min_ang_alpha = std::min(0.15F, alpha_)` へ修正 | gtest: `conf=0.15` 変更後の Stage-3 照合、`alpha=0.10` 時の単調増加ゲイン確認 |

**Phase 4 固有の検証コマンド**
```bash
BUILD_TESTING=ON ./build && (cd ros && colcon test --packages-select umeonigiri_vision umeonigiri_lidar && colcon test-result --verbose)
```

---

### Phase 5: アーム IK・把持・URDF・YAML 単一定義整合

- **ブランチ**: `fix/arm-ik-urdf-config-consistency`
- **worktree**: `.worktrees/arm-ik-urdf-config-consistency`
- **着手順序の根拠**: 物理値のユーザー判断（D1/D2）に依存する項目を含むため最後に独立ブランチとして実施する。
- **事前確認**: D1（J2 肩サーボ実可動上限）、D2（グリッパー全開角）

| ID | 重要度 | 対象 `file:line` | 発生メカニズム・影響 | 具体的な修正内容 | 追加する回帰テスト |
|---|---|---|---|---|---|
| M-6 | High | `ros/src/umeonigiri_arm_kinematics/include/umeonigiri_arm_kinematics/arm_ik_4dof.hpp:27-32`, `umeonigiri_moveit_config/src/arm_serial_bridge.cpp:45-58, 171-183, 266-267`, `auto_grasp_real.yaml:75, 121-125`, `serial_bridge/src/frames.cpp:33-37` | J2 プロトコル上限 `1800` (`+90°`) と IK/URDF 上限 `1.85 rad` (`+106°`) が不一致。遠距離把持で最大 16°（TCP 約 65〜80 mm）手前でクランプされつつ `/joint_states` は未クランプ値を配信 | D1 確定値で `meister_robot.yaml` / `ArmGeometry::limits[1]` / URDF / `servo_center_deg` / `kMaxShoulder` を単一定義化。`arm_serial_bridge` はクランプ後に逆変換した実指令角を `current_pos_` に格納 | gtest: 境界値指令時に `/joint_states` と送信サーボ値が一致すること |
| M-7 | High | `ros/src/umeonigiri_arm_kinematics/include/umeonigiri_arm_kinematics/arm_ik_4dof.hpp:139-142, 176-188, 444-478` | `build_cartesian_linear_trajectory()` で背面折り返し×非垂直ピッチ時にピッチ符号が二重反転し `dq > 0.55` で軌道生成失敗。`solve_ik_4dof_fixed_pitch()` で `j2` に `wrap_angle_pi()` が欠落 | 背面折り返し（半径符号負）時は `-q234` を forward-radial 規約のピッチとして取り出して補間。`j2` に `wrap_angle_pi()` を適用 | gtest: 背面斜め直線軌道生成の成功、`l2 > l1` 条件での `j2` 正規化 |
| M-10 (a) | Medium | `ros/src/umeonigiri_moveit_config/src/auto_grasp_node.cpp:726-751, 1834-1850, 2079-2166, 2449-2477`, `include/umeonigiri_moveit_config/grasp_core.hpp:1110-1174` | 制動・位置合わせ移動後に旧 `scan_u/v/joints` が残存し斜め光線高さ推定が +80 mm 級ずれる。4-DOF その場回転方位合わせが逆効果。`cleanup:` が E-STOP 中も `"RECOVERY"` → `"SEARCHING"` へ上書き | 移動後に `scan_joints.reset(); scan_u = -1.0; scan_v = -1.0;`。4-DOF 方位合わせは削除または横移動＋再正対に置換。`cleanup:` で `estop_active_.load()` 真なら `"ESTOP"` を維持 | gtest: ベース移動後の旧光線無効化、E-STOP 中状態維持確認 |
| M-10 (c) | Medium | `ros/src/umeonigiri_description/urdf/chassis.xacro:4, 106-111`（関連 `real_robot.launch.py:267`, `active_suspension_core.hpp:41-46`） | 実機（`use_gazebo=false`）で `rocker_right_joint` に `<mimic multiplier="-1.0"/>` が付き、4 軸独立サスペンション制御と TF が逆符号 | 4 軸独立サーボ構成に合わせて `<mimic>` を削除（受動差動バー模擬時のみ明示引数化） | URDF 展開検査（実機プロファイルで `<mimic>` 非含有） |
| M-10 (d) | Medium | `ros/src/umeonigiri_description/urdf/arm_camera.xacro:67-80`, `camera.xacro:53-55`, `umeonigiri_moveit_config/launch/auto_grasp.launch.py:173` | `arm_camera.xacro` / `camera.xacro` に optical frame がなく軸が 90° 回転。`auto_grasp.launch.py:173` の `frame_id` が `virtual_arm_camera_link` で画像ヘッダの `virtual_arm_camera_optical_frame` と不一致 | `rpy="-1.57079632679 0 -1.57079632679"` の `*_optical_frame` を追加し `<gz_frame_id>` に設定。`auto_grasp.launch.py:173` を `virtual_arm_camera_optical_frame` に修正 | `verify_urdf_render.py` または URDF TF 軸チェック |
| C-13 | Medium | `ros/config/meister_robot.yaml:40-73, 152, 169-177`, `firmware/main_board/include/arm.h:24`, `command.h:25, 68`, `kinematics.h:25, 42`, `meister_config.h:131-187`, `firmware/foc_sensorless/include/sl_power_profile.h:12-65` | (1) グリッパー上限 `1800` vs `600`、(2) `max_linear_mm_per_sec`（14 rps 基準 `396`） vs FOC 上限 `12.0 rps`、(3) `kinematics.h`/`command.h` ロッカー 2 軸 vs YAML 4 軸、(4) `PowerProfile` 定数未使用、(5) `SteeringId`/`ArmId` 連番前提・ピンマクロガード入れ子 | D2 確定値でグリッパー統一。FOC 最大 rps と `max_linear_mm_per_sec` を整合。ロッカー 4 軸化（不要なら設計整合）。`sl_drive.cpp` / `sl_state_machine.cpp` で `PowerProfile` 参照。`kBusSteeringIds`/`kBusArmIds` 参照＆ピン個別 `#ifndef` 化後、`python3 tools/gen_config.py` 再実行 | `python3 tools/gen_config.py --check`、`pio test -e native`、`pio run` 単一ピン上書きビルド確認 |

**Phase 5 固有の検証コマンド**
```bash
python3 tools/gen_config.py --check
BUILD_TESTING=ON ./build && (cd ros && colcon test --packages-select umeonigiri_arm_kinematics umeonigiri_moveit_config umeonigiri_description && colcon test-result --verbose)
```

---

## 3. 共通検証ゲート（各 Phase / PR 共通・順序固定）

1. 静的チェック・設定整合: `python3 tools/gen_config.py --check`（YAML/生成ヘッダを触る場合必須）
2. ファームウェア単体テスト: `(cd firmware/main_board && pio test -e native)`
3. ROS 2 単体テスト: `BUILD_TESTING=ON ./build && (cd ros && colcon test --packages-select <pkg> && colcon test-result --verbose)`
4. 全ビルド: `./build` および対象ファームウェアの `pio run` 全 env（`main_board` は `esp32dev`, `esp32dev_usbuart`, `esp32s3dev_usbuart`）
5. 差分レビュー（R6）: worktree 内で `git diff main...HEAD` を確認
- 実機挙動・通信を変える Phase（Phase 1, 2, 5）は、`umeonigiri_comm_check` 全 3 ステップ（`uplink` / `downlink` / `err_flag`）合格まで実機確定としない（AGENTS.md §3 / R10）。

---

## 4. 実機確認事項（★要確認★）

| 対象 | 確認内容 | 対応 Phase |
|---|---|---|
| PWM サーボ（J2 / ロッカー 4 軸） | 起動・E-STOP 解除直後の初回パルス幅が 1000..2000 µs に収まること（オシロまたは実サーボ確認） | Phase 1 (`C-4`) |
| STS3235 半二重バス | `MSTE_BUS_RESP_TIMEOUT_US` (`3000 µs`)・`MSTE_BUS_INTER_FRAME_GAP_US` (`200 µs`) の実バス余裕、ノイズ時 `ping()` 挙動、0°/360° 境界静止時の安定性 | Phase 1 (`C-11`, `M-3`) |
| `foc_sensorless` | `/foc/arm` の `#ROLE` ハンドシェイク成功、フォールト発生→解除復帰、RESYNC 後の減速解除、片輪ゼロ速度挙動（D3） | Phase 1 (`C-1`, `C-2`, `C-7`, `C-10`) |
| `m5stack_imu` | 長時間稼働での I2C エラー非発生、画面描画周期（約 30 Hz）安定 | Phase 1 (`C-8`) |
| 外部 IMU 併用オドメトリ | `enable_m5_imu=true` 実走行時の方位ドリフト・スパイク非発生、BNO055 経路での坂道ピッチ反映 | Phase 2 (`C-9`, `C-12`) |
| J2 肩サーボ・グリッパー | 実機メカ可動域の一次計測（D1: `+90°` vs `+106°`、D2: `60°` vs `180°`） | Phase 5 (`M-6`, `C-13`) |

---

## 5. 参考: 監査で整合確認済みだった主要モジュール

- `main_board` ↔ `umeonigiri_serial_bridge`: `meister_protocol.h/.cpp` 共有による全 12 フレームのペイロード長・エンディアン・CRC-8/MAXIM・オフセット一致
- `m5stack_imu` ↔ `umeonigiri_imu_bridge`: `imu_protocol.h/.cpp` 共有による 22 B フレーム長・XOR チェックサム・単位変換・ヨー角符号一致、ZYX オイラー角速度ヤコビアン整合
- `umeonigiri_autonomy`: `chassis_4ws_kinematics.hpp`（ICR 速度・舵角式・`±π/2` ヒステリシス）、`jps_search.cpp`（64-bit SWAR・角切り防止）、`active_suspension_core.cpp`（`+Y` ピッチ符号整合）、`map_generator.cpp`
- `umeonigiri_lidar`: D500 CRC8（多項式 `0x4D`）、47 B 構造、`TiltTransform` の `R_y(pitch) * R_x(roll)` 射影符号、`MotionHistoryBuffer::BuildDeskewTable` および `DeskewPointSE2` の剛体変換式
- `umeonigiri_vision`: V4L2 `CAP_PROP_POS_MSEC` + `steady_clock` によるタイムスタンプ復元式
- `umeonigiri_description`: 車輪半径 `0.090 m`、ホイールベース・トレッド、`base_link -> lidar_link` オフセット、アームリンク長・マウント位置・手先カメラオフセットの URDF と計算コード間の一致
- 設定生成: `python3 tools/gen_config.py --check` 一致（`generated_config.h` と `ros/config/meister_robot.yaml`）
