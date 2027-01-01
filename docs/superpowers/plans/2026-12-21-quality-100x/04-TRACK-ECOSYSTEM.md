# Track 4: 周辺サブシステム底上げ＆統合CIゲート 実装仕様書

> **親計画書**: [00-MASTER-PLAN.md](00-MASTER-PLAN.md)
> **対象**: `ros/src/umeonigiri_webnav/`, `ros/src/umeonigiri_vision/`, `ros/src/umeonigiri_moveit_config/`, `tools/`, `scripts/`
> **基本方針**: 走行3領域（Track 1–3）の100倍化を支える運用UI・視覚/把持基盤・ワンコマンド品質ゲートを R1/R4/DESIGN.md v3 準拠で仕上げる。

---

## 1. タスク詳細仕様

### T4.1 Web UI（`umeonigiri_webnav`）の本番運用強化 & P21 解消

#### 1.1 保存地図の永続化（`docs/pitfalls.md` P21 解消）
- **現状のバグ**: `ros/src/umeonigiri_webnav/launch/umeonigiri_webnav.launch.py:32` が `install/umeonigiri_autonomy/share/.../maps` を `maps_dir` に渡しており、`rm -rf ros/install` で保存地図が全消失する。
- **修正仕様**:
  1. `mode_worker.hpp/.cpp` に `maps_dir_`（書き込み先、既定 `${MEISTER_MAPS_DIR:-$HOME/.local/share/meister/maps}`）と `builtin_maps_dir_`（読み取り専用フォールバック、パッケージ `share/umeonigiri_autonomy/maps`）の2層探索を導入する。
  2. `ListMaps()` は両ディレクトリをマージして重複排除（ユーザー保存を優先、ビルトインには `builtin: true` フラグを付与して誤削除を防止）。
  3. `SaveMap()` は常に `maps_dir_` へアトミック保存（一時ファイル書き込み→リネーム）、`DeleteMap()` は `maps_dir_` 配下のみ許可（パストラバーサル防止維持）。
  4. `test_map_store.cpp` に「ビルトイン保護」「ユーザー上書き優先」「クリーンディレクトリ自動生成」の gtest を追加。

#### 1.2 ハードウェアヘルス＆全系 E-STOP 統合 UI（`DESIGN.md` v3 厳守）
> `DESIGN.md` v3 の鉄則（ドロップシャドウ・グラデーション・ネオングロー・KPIカード羅列を一切禁止、1pxヘアラインと明度差のみ）を厳守する。

- **バックエンド API 追加（`http_app.cpp` の `/.*` 静的ルートより前に登録 — P20 準拠）**:
  - `GET /api/hw/health`（ノンブロッキングキャッシュ読み出し、`< 1 ms` — P16 準拠）:
    - `/foc/health`（6輪の `state`, `vel_rps`, `iq_a`, `vin_v`, `ibus_a`, `thermal_pct`, `as5600_warn`）
    - `/esp32/servo_health`（STS3235 ID 1–8 の `angle_deg`, `load_pct`, `volt_v`, `temp_c`, `hw_error`）
    - `/system/estop_state`（`active`, `reason`, `source`, `can_clear`）
  - `POST /api/estop/engage` / `POST /api/estop/clear`（`SafetySupervisor` サービスを非同期ワーカー経由で呼び出し、タイムアウト `2 s`）。
- **フロントエンド表示**:
  - 最下段 32px ステータスバーに `PWR 11.8V 2.4A` と `ESTOP OK/ACTIVE` を常時表示（`--green` / `--amber` / `--red`）。
  - 右インスペクタのタブ `[経路][アーム][ログ]` に **`[HW]`** タブを追加し、1px 罫線テーブルで FOC 6輪と STS3235 8軸の数値をモノスペース（`JetBrains Mono`）表示。
  - E-STOP 発火時はトップコマンドバー直下に 28px の `--red` 帯を表示し、原因コードと「確認して解除」ボタンのみを配置。

#### 1.3 フロントエンド巨大ファイル分割（R1）
- `webui/app.js` (1,037行) を以下へ分割（ビルドレス Vanilla ES Modules 維持）：
  - `webui/js/store.js`（~200行：状態管理＋イベント購読）
  - `webui/js/poller.js`（~180行：重複防止 `polling` フラグ付きポーリング制御 — P16 準拠）
  - `webui/js/hw_panel.js`（~220行：FOC/STSヘルス描画＋E-STOPバナー）
  - `webui/app.js`（~320行：初期化・レイアウトスプリッタ・ショートカット結線のみ）

---

### T4.2 Vision（`umeonigiri_vision`）の安定化・分割・RK3588 CPU余力確保

#### 2.1 R1 準拠の分割マップ
- `yolo_grasp_node.cpp` (1,747行) →
  - `yolo_grasp_capture.cpp`（~300行：V4L2ダイレクトキャプチャ＆ROSトピック入力切替）
  - `yolo_grasp_pipeline.cpp`（~350行：NPUワーカープール投入・トラッカー更新・把持候補生成）
  - `yolo_grasp_draw.cpp`（~220行：サブスクライバ存在時のみの軽量アノテーション描画）
  - `yolo_grasp_node.cpp`（~320行：ROS 2 コンポーネント配線・パラメータ宣言のみ）
- `rknn_yolo.cpp` (1,005行) →
  - `rknn_yolo_postprocess.cpp`（~320行：DFLデコード・スコア合計ガード・NMS）
  - `rknn_yolo.cpp`（~350行：RKNNコンテキスト管理・前処理・推論実行）

#### 2.2 カメラ露光・FPSロックの標準化（P14 対策）
- `tools/vision/lock_camera_v4l2.sh` を `real_robot.launch.py` 起動前（または `launch` スクリプトのハードウェア起動パス）で自動実行し、暗所での長露光 1 Hz 落ちを防止。失敗時は致命終了せず `WARN` ログを出して継続。
- RK3588 実機同時稼働プロファイル（Nav2 50 Hz + SLAM + D500 + RKNN NPU 3ワーカー）で `/proc/<pid>/stat` 積分と Nav2 `controller_server` 周期ジッタを計測し、`docs/perf/` に記録。

---

### T4.3 Arm 把持（`umeonigiri_moveit_config`）の分割＆実機検証ゲート整備

#### 3.1 `auto_grasp_node.cpp` (2,731行) の関数レベル分割マップ（R1）
| 新規ファイル | 移設する関数（元 `auto_grasp_node.cpp` 行番号） | 目安行数 |
| :--- | :--- | :---: |
| `arm_base_motion.cpp` | `cancel_nav2_goals`(:980), `brake_and_settle_base`(:991), `rotate_base_by`(:1034), `shift_base_by`(:1126) | ~300 |
| `arm_trajectory_exec.cpp` | `publish_endpoint_states`(:1273), `send_trajectory`(:1296), `move_joint_quintic`(:1347), `move_cartesian_linear`(:1370), `command_gripper`(:1416) | ~280 |
| `arm_grasp_visuals.cpp` | `update_planned_visuals`(:1445), `publish_rviz_visuals`(:2375) | ~340 |
| `arm_pick_place_fsm.cpp` | `reacquire_stationary_target`(:1213), `execute_pick_and_place`(:1848) | ~380 |
| `auto_grasp_node.cpp` | コールバック（`on_joint_states`, `on_odom`, `on_map`, `on_detections`, `on_trigger` 等 :464–979）とノード配線 | ~360 |

#### 3.2 実機移行ゲート & グリッパ負荷フィードバック（R4 厳守）
- `auto_grasp_real.yaml` の `geometry_verified: false` を厳守（未実測のまま物理アームを動かさない）。
- Track 3 の `/esp32/servo_health`（ID 8 グリッパの `load_permille`）を `command_gripper()` の把持完了判定へ接続し、負荷 `> 450‰`（`★要確認★` 実機調整値）が `150 ms` 継続したら `kGripperStop`（現在位置ホールド）を送って対象物破損・サーボ焼損を防ぐ。
- `docs/appendix/moveit-setup.md` に実機4段階ゲート（①単軸ゼロ点・方向確認 → ②`calibrate_hand_eye_aruco.py` Hand-Eye較正 → ③低速ソフトリミット単軸動作 → ④実物把持検証）を追記。

---

### T4.4 ワンコマンド統合品質ゲート（`tools/ci_quality_gate.sh`）

どのAIセッションでもマージ前レビュー（R6）で必ず実行する統合ゲートスクリプトを新規作成する。

#### 実行ステップと終了コード規約
```bash
./tools/ci_quality_gate.sh [--fast] [--with-sim-bench]
```
1. **Step 1: 設定単一出所チェック (R2)** — `python3 tools/gen_config.py --check`
2. **Step 2: 文字化けスキャン (P11 準拠)** — 3パターン限定（非ASCII直後の英字3文字以上 / ハングル / `U+FFFD`）。全CJK禁止はしない。
3. **Step 3: 巨大ファイル増加ガード (R1)** — `git diff --name-only main...HEAD` の新規・変更ソースファイルが 450行を超えている場合に警告（新規ファイルは 450行超で FAIL）。
4. **Step 4: ファームウェア全ビルド＆Unityテスト**
   - `firmware/main_board`: `pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart` + `pio test -e native`
   - `firmware/foc_sensorless`: `pio run -e openloop_m0 -e sensorless_m0 -e openloop_front -e sensorless_front` + `pio test -e native`
   - `firmware/foc_rover`: `pio test -e native`
   - `firmware/m5stack_imu`: `pio test -e native`
5. **Step 5: ROS 2 & Tools & WebUI テスト**
   - `./build`
   - `(cd ros && colcon test && colcon test-result --verbose)`
   - `pytest tools/tests`
   - `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs`
6. **Step 6 (`--with-sim-bench` 指定時)**: `./tools/run_autonomy_bench.sh --all` を実行し、全シナリオ合格を検証。

---

## 2. 完了定義（DoD）
- `tools/ci_quality_gate.sh` がクリーンな worktree で終了コード 0 で完走する。
- `umeonigiri_webnav` / `umeonigiri_vision` / `umeonigiri_moveit_config` の全テストが 100% PASS。
- クリーンビルド（`rm -rf ros/install && ./build`）後も、Web UI から保存した地図が消失せず再読み込みできる。
