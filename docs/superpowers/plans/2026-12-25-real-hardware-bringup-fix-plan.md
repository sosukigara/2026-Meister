# 実機投入前バグ修正計画（2026-12-25）

> 出所: 2026-12-25 の静的コード監査（5 領域並列）。**ビルド・テスト・実機検証は未実施（✗ 未検証）**。
> 各項目の `file:line` は監査時点（main `3d7d379`）のもの。着手時に再確認すること（R5/R10）。
> 方針: 1 PR = 1 領域、worktree で作業し merge で着地（R13）。物理値は推測で埋めず ★要確認★ で隔離（R4）。

## 0. 着手前の決定事項（ユーザー確認待ち）

| # | 決定事項 | 影響 |
|---|---|---|
| D1 | 本番 FOC ファームを `foc_sensorless`(460800) / `foc_rover`(115200) のどちらにするか | **確定・反映済み**: `foc_sensorless` @ `460800`（P2-1） |
| D2 | FOC ブリッジを ASCII のまま運用か、`sl_proto` バイナリ CRC へ移行か | **確定・反映済み**: `sl_proto` バイナリ CRC-8 既定（ASCII フォールバック維持, P2-1） |
| D3 | 4WS の機構最大切れ角（30° か 60° 以上か） | P5-5 |
| D4 | カメラ台数・取付（車体前 / 手先 / 両方） | **確定**: 手先のみ（EMEET C960 ×1, P5-8） |

## 1. フェーズと順序

安全に直結する順。P1〜P3 完了までは実機に 12 V を入れない。

### P1. 非常停止・フェイルセーフ（最優先）
| ID | 内容 | 場所 |
|---|---|---|
| P1-1 | webnav に `/estop` Publisher、`/foc/arm`・`/foc/stop` クライアントと UI ボタン。停止時 `auto_grasp_node` も止める | `umeonigiri_webnav/src/http_app.cpp`, `teleop_worker.cpp`, `gamepad_worker.cpp` |
| P1-2 | FOC `StepControl` と `EmergencyStopAll` の競合排除（送信世代カウンタ or 専用 mutex） | `foc_bridge_core.cpp` |
| P1-3 | serial_bridge / foc_bridge 間の E-STOP 相互伝搬、E-STOP 中は零 Twist 維持、main_board 断時も watchdog でゼロ化 | `serial_bridge_node.cpp`, `bridge_core.cpp`, `foc_bridge_node.cpp` |
| P1-4 | main_board: Heartbeat 監視実装、`stateFlags` 出力、`estopReason==0` を非ゼロ既定に | `command_dispatch.cpp`, `feedback.cpp` |
| P1-5 | `active_suspension_controller` に `enabled`/`geometry_verified`(既定 false) ゲートと軸別極性設定 | `real_robot.launch.py`, `active_suspension_core.cpp` |

### P2. 駆動系（FOC）が動くこと
| ID | 内容 | 場所 |
|---|---|---|
| P2-1 | ボーレート/プロトコルを単一定義へ統一（D1/D2）。`foc_baud` 強制上書き廃止、`monitor_speed` 同期 | `real_robot.launch.py`, `foc_bridge_node.cpp`, `sl_config.h`, `platformio.ini` |
| P2-2 | `./launch` に `MEISTER_FOC_*_PORT` / `MEISTER_DRIVE_PROFILE` を追加（by-path 前提） | `launch` |
| P2-3 | 協調同期の 40% 不動点修正（前回指令基準・加速中は抑止） | `foc_bridge_core.cpp:344-420` |
| P2-4 | `OpenSerialPort` の `HUPCL` クリアと DTR/RTS 同時解除。`ArmAll` を `#ROLE`/`CAL_OK` 逐次ハンドシェイク化（fail-closed） | `serial_link.cpp`, `foc_bridge_core.cpp` |
| P2-5 | `#ROLE` 不一致で即 E-STOP | `foc_bridge_core.cpp` |
| P2-6 | `foc_sensorless`: Thermal I2t 復帰、`0xAA` 永続ラッチ解消、片 ch 停止時の両 ch 停止、3S LiPo プロファイルを単一ソース化（UVLO 9.9 V） | `sl_safety_math.h`, `sl_drive.cpp`, `main.cpp`, `sl_power_profile.h` |
| P2-7 | `foc_sensorless`: AS5600 断線検知、2ch 合計過電流、M1 テレメ統合、バイナリ Calib の事前 disarm | `sl_board.cpp`, `main.cpp`, `sl_drive.cpp` |

### P3. Main Board / STS3235 バス
| ID | 内容 | 場所 |
|---|---|---|
| P3-1 | READ 送信エコーを Status として受理しない。WRITE 応答の受信破棄。緊急トルク OFF はブロードキャスト/SYNC_WRITE | `hal/bus_servo.cpp` |
| P3-2 | 起動ソフトスタート後に軸種別の運転速度/加速度を適用。グリッパーの 500 ms hold 廃止 | `bus_servo.cpp`, `command_dispatch.cpp`, `arm.cpp` |
| P3-3 | `ready_` 検査と再 `begin()`。`syncWriteGoalPos` は ready 軸のみ | `bus_servo.cpp`, `base_chassis.cpp`, `arm.cpp` |
| P3-4 | PWM `disable()` で `has_duty_=false`、解除後は明示ランプ | `hal/pwm_servo.cpp` |
| P3-5 | ID 別失敗カウンタ+バックオフ、重複ポーリング廃止、`holdSafeState` で勝手にトルク OFF しない | `bus_servo.*`, `feedback.cpp`, `arm.cpp` |
| P3-6 | `kFbServoHealth` をテーブル駆動化・失効タイマー、Present Position の符号ビット処理 | `feedback.cpp`, `bus_servo.cpp` |
| P3-7 | `platformio.ini` の YAML 由来 `-D` を削除し `generated_config.h` を SSOT 化。軸別 direction/offset を YAML 化 | `platformio.ini`, `meister_config.h`, `gen_config.py` |

### P4. ROS ブリッジ・IMU・LiDAR
| ID | 内容 | 場所 |
|---|---|---|
| P4-1 | フォールバック舵角の ±π/2 折り返し、`steer_invert` の FB 側反転、`/odom` の `vy` 反映 | `ackermann_imu_odometry.hpp`, `serial_bridge_node.cpp`, `odometry_publisher.cpp` |
| P4-2 | v2 `kFbState` 対応（`UpdateWheelFeedback` の 0 投入廃止、診断項目の配信） | `feedback.cpp`, `feedback_publisher.cpp` |
| P4-3 | `D500Node` デストラクタ順と timer cancel、`deskew_sign/min_*` を `BuildDeskewTable` へ反映、購読 0→1 でバッファクリア | `d500_node.cpp`, `motion_history_buffer.hpp` |
| P4-4 | M5Stack IMU: `TxTask` で `Serial` 接続確認、IMU 取得を専用タスクへ分離、誤タッチ Yaw リセット廃止、bridge に無受信再接続と警告 | `m5stack_imu/src/main.cpp`, `imu_bridge_node.cpp` |

### P5. Launch / Nav2 / TF / Vision / WebUI
| ID | 内容 | 場所 |
|---|---|---|
| P5-1 | `real_robot.launch.py` に `arm_serial_bridge` 追加、URDF を xacro 生成へ、実機 `/joint_states` 配信 | `real_robot.launch.py`, `umeonigiri_description` |
| P5-2 | mapping↔localization 切替: amcl 起動時も slam_toolbox を含め、切替で `load_map` | `real_robot.launch.py`, `mode_worker.cpp`, `nav_mode_manager_main.cpp` |
| P5-3 | `compile_launch_plan.py` を複数コンテナ対応（または明示的に LaunchService 分岐） | `scripts/compile_launch_plan.py` |
| P5-4 | `yolo_grasp` を A76 側へ分離、コンストラクタ例外を再接続ループへ委譲 | `real_robot.launch.py`, `yolo_grasp_node.cpp` |
| P5-5 | Nav2 ゴール許容を実機向けに緩和、角速度上限を FOC 上限に整合、舵角上限（D3） | `real_nav2_params.yaml`, `serial_bridge_node.cpp` |
| P5-6 | LiDAR `mask_box_enabled` と自機マスク（実測後に値確定） | `real_robot.launch.py` |
| P5-7 | `CommandWorker` を `/scan` 安全ゲート付きに、速度上限を実機値と連動。長時間 API を非同期化 | `command_worker.cpp`, `mode_worker.cpp` |
| P5-8 | ONNX 時の座標系 640×360 統一、`/dev/video0` を引数化（D4）、`./launch` の `librknnrt.so` 判定・`download_model.py` 名・WebUI トークン curl | `pc_vision.launch.py`, `launch` |

## 2. 検証ゲート（各 PR 共通、順序固定）
1. typecheck/lint 相当 → 2. `cd firmware/main_board && pio test -e native` → 3. `colcon test --packages-select <pkg>` → 4. `./build`（全 4 ビルド, R6）→ 5. 差分レビュー `git diff main...HEAD`。
- 各バグに回帰テスト（gtest/Unity）を先に書く（例: 協調同期の不動点、READ エコー誤パース、E-STOP 後の `W` 非送信）。
- 実機 `comm_check` 3 ステップ合格までコミットしない運用ルール（AGENTS.md §3）は維持。

## 3. 実機到着後の確認（★要確認★、コードでは確定不可）
- FOC: シャント刻印（10 mΩ/1 mΩ）、VIN 分圧実測、GPIO12 起動安定、極対数、全 6 輪の回転・AS5600 符号、by-path 固定。
- サーボ: DS 150 kg の PWM 幅/角度/耐圧/左右極性、STS3235 の ID・ResponseLevel・エコー有無・タイミング、最大舵角。
- アーム: 全 `TODO(calibrate)`（中心・符号・範囲・グリッパー開度・手先カメラ外部パラメータ）。
- センサ: Tab5 取付向きと軸、LD-D500 の向き・マスク、カメラ構成と `/dev/v4l/by-id`。
- 電源: 3S 容量/C、SBC 5 V 供給、ヒューズと物理 E-Stop。

## 4. 触らないもの
- シミュレーション専用経路、`firmware/foc_test` 系の統合済み資産、未計測値の「推測埋め」。
