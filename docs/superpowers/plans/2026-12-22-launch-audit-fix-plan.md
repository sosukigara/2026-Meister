# Meister `./launch` 実測監査 & 詳細修正計画書

- **作成日**: 2026-12-22
- **対象リポジトリ**: `/home/so/Meister` (`main` @ `1378691`)
- **検証環境**: Ubuntu 24.04 (`x86_64`), ROS 2 Jazzy, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `DISPLAY=:1` (GPU あり), 実機シリアルデバイス未接続
- **目的**: `./launch --sim grasp_arena` および `./launch`（実機配線モード）を実際に起動・終了して検出した障害・課題を根本原因レベルで整理し、実装担当 AI が迷わず修正・検証できる手順書を提供する。

---

## 0. 実装担当 AI 向け前提ルール（`AGENTS.md` 準拠）

1. **Worktree 必須（R13）**: `main` チェックアウト（`/home/so/Meister`）で直接ファイル編集・ビルド・コミットしないこと。必ず以下で作業用 worktree を作成し、その中で完結させる。
   ```bash
   cd /home/so/Meister
   git fetch origin
   git worktree add -b fix/launch-reliability .worktrees/fix-launch-reliability origin/main
   ```
2. **ビルド・テスト基準**:
   - ROS 2 ビルドは worktree ルートで `./build`。
   - `ros/src/` から `MSTE_*` マクロを直接参照しない。
   - 1 ファイル 1 責務、コメントは WHY のみ（R1, R9）。
   - 未検証の項目を「問題なし」と書かず、`実測済み` / `★要確認★` / `✗ 未検証` を区別する（R10）。
   - コミットは論理単位（例: `fix(launch): ...`, `fix(container): ...`, `fix(vision): ...`）に分割する（R12）。
   - 明示指示がない限り `git push` しない。

---

## 1. 実測サマリー

| 検証ケース | 結果 | 主な観測事実 |
|---|---|---|
| `./launch --sim grasp_arena`（そのまま実行） | **失敗（60秒タイムアウト）** | ノード間 DDS ディスカバリが全面停止。`ros_gz_sim` が `/robot_description` 待ちで無限ループ、`lifecycle_manager_navigation` が `behavior_server/get_state` 待ち、Web UI `/api/status` が `nav2_ready: false` のままタイムアウト。終了時に `.meister_component_container` が `Aborted (core dumped)`、8 プロセスが `SIGKILL`。 |
| DDS 疎通切り分けテスト | **原因特定** | `rmw_cyclonedds_cpp + SUBNET` → 通信不能 (`RC=137`)、`rmw_cyclonedds_cpp + LOCALHOST` → 正常 (`RC=0`)。`launch` が `.meister_launch_env_cache.sh` 内の `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` で `LOCALHOST` 既定値を潰していた。 |
| `./launch --sim grasp_arena`（`LOCALHOST` 強制・ヘッドレス） | **起動成功（4.4秒） / 終了時問題あり** | 全 27 ノード・111 トピックが起動し `/clock`, `/odom`, `/scan`, `/map`, Web UI (`/api/status`, `/api/pose`, `/api/map`, `/api/arm/status`) が応答。ただし SIGINT 時に `behavior_server` 先行終了による `CRITICAL FAILURE` 発火＋1.5 秒待機超過でコンテナが `SIGKILL`。 |
| `./launch`（実機配線モード・ハード未接続） | **起動するが品質課題あり** | `detection_node` が ONNX モデル不在で即死、`pc_camera` が 200ms 間隔（5Hz）で `open failed (backend=200)` を連打、`global_costmap` が 500ms 間隔で TF タイムアウト連打。 |

---

## 2. 課題マトリクス

| ID | 優先度 | 対象領域 | 概要 |
|---|---|---|---|
| **T1** | **P0** | `launch` | 環境キャッシュ（`.meister_launch_env_cache.sh`）が `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` を注入し、`LOCALHOST` 既定値を無効化 → DDS 全面不能 |
| **T2** | **P0** | `launch`, `scripts/meister_fast_container.cpp` | 終了時（SIGINT）に `.meister_component_container` が `Aborted (core dumped)` または 1.5 秒タイムアウトで `SIGKILL` される |
| **T3** | **P1** | `launch`, `ros/src/umeonigiri_vision/` | 実機モードで ONNX モデル不在時に `detection_node` が即死、`pc_camera` が未接続時に 5Hz でエラーログ洪水 |
| **T4** | **P1** | `ros/src/umeonigiri_webnav/src/nav_worker.cpp` | `nav2_ready` が `bt_navigator` 起動時点で即 `true` になり、`velocity_smoother` / `map_saver` 起動完了前に「起動完了」と判定するレース条件 |
| **T5** | **P1** | `launch`, `build`, `ros/install/` | 最新コミット未ビルドのまま旧成果物を警告なしで起動＋`ros/install/` と `ros/src/` に旧パッケージ名が残存 |
| **T6** | **P2** | `launch`, `ros/src/umeonigiri_webnav/` | `MEISTER_WEBUI_PORT` がヘルスチェック・表示・C++ サーバで未反映（`8088` ハードコード） |
| **T7** | **P2** | `launch`, `simulation.launch.py`, `scripts/meister_fast_build.cpp` | `/tmp/meister_*.sdf` のリーク＋キャッシュによる `grasp_arena` ランダム配置無効化、および `/dev/shm/sem.fastrtps_*` の削除漏れ |
| **T8** | **P2** | `umeonigiri_description/urdf/`, `launch` | URDF の `gz_frame_id` 警告（3件）・DART 重複名警告（4件）、起動案内メッセージの不整合、Webnav テストのハング調査 |

---

## 3. 詳細修正タスク

### T1 [P0]: `ROS_AUTOMATIC_DISCOVERY_RANGE` のキャッシュ上書き修正と DDS 設定の可視化

#### 対象ファイル
- `/home/so/Meister/launch`（80–195 行目付近）

#### 現象と根本原因
1. `launch:89-126` で `ros/install/.meister_launch_env_cache.sh` を `source` する。このキャッシュは `/opt/ros/jazzy/setup.bash` 実行結果の環境変数差分を保存しており、7 行目に `export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` を含む。
2. その後 `launch:146` で `export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"` を実行するため、既に `SUBNET` が設定済みと判定され `LOCALHOST` が効かない。
3. `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` かつ複数 NIC（`enp0s31f6` + `tailscale0`）の環境では `SUBNET` でマルチキャストディスカバリが失敗し、全ノード間通信が不能となる。
4. さらに FastDDS プロファイル生成（`launch:155-193`）は `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 時には無効であるにもかかわらず、現在の RMW / ドメイン / ディスカバリ範囲が起動ログに表示されないため障害原因が分かりにくい。

#### 修正内容
1. `launch` の `ENV_CACHE` 読み込み**前**に、呼び出し元が明示指定した値を退避する：
   ```bash
   _CALLER_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE-}"
   ```
2. `ENV_CACHE` 生成時（`launch:106` の `case "$k" in`）の除外変数に `ROS_AUTOMATIC_DISCOVERY_RANGE` を追加し、キャッシュファイル自体に `SUBNET` を焼き込まないようにする（既存の古いキャッシュを無効化するため、`launch` のタイムスタンプ比較またはバージョンコメントで再生成を確実にする）。
3. `launch:146` を以下のように変更し、呼び出し元が明示設定した場合のみそれを尊重し、未指定時は確実に `LOCALHOST` を設定する：
   ```bash
   export ROS_AUTOMATIC_DISCOVERY_RANGE="${_CALLER_DISCOVERY_RANGE:-LOCALHOST}"
   unset _CALLER_DISCOVERY_RANGE
   ```
4. `launch:156` の `_ensure_fastdds_profile` は `RMW_IMPLEMENTATION` が `rmw_cyclonedds_cpp` 等の非 FastDDS の場合はスキップしてよい（または FastDDS 時のみ適用）。
5. 起動バナーに 1 行で DDS 設定を出力する：
   ```bash
   echo "=== DDS: domain=${ROS_DOMAIN_ID} / range=${ROS_AUTOMATIC_DISCOVERY_RANGE} / rmw=${RMW_IMPLEMENTATION:-default} ==="
   ```

#### 検証手順・完了条件
- `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE= ./launch --sim grasp_arena` で `DDS: domain=... / range=LOCALHOST` と表示され、15 秒以内に `nav2_ready: true`（`起動完了！`）となること。
- `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` を明示指定した場合は `range=SUBNET` が維持されること。

---

### T2 [P0]: 終了時（SIGINT）のクラッシュ（`Aborted`）と `SIGKILL` 発生の解消

#### 対象ファイル
- `/home/so/Meister/launch`（549–580 行目付近、`cleanup()`）
- `/home/so/Meister/scripts/meister_fast_container.cpp`（435–586 行目付近）

#### 現象と根本原因
1. **コンテナの異常終了 (`Aborted (core dumped)`)**:
   - ディスカバリ未成立状態等で `lifecycle_manager_navigation` が `Waiting for service behavior_server/get_state...` を待機中に `SIGINT` を受けると、`rclcpp` コンテキスト無効化後もログ／サービス待機スレッドが走り、`rcutils_set_error_state()` 上書き警告の後に `terminate called without an active exception` でクラッシュした。
2. **終了順序とタイムアウト不足による `SIGKILL`**:
   - `launch:557-559` が `ALL_PIDS` 全員に一斉 `SIGINT` を送るため、単独プロセスの `behavior_server` が先に落ち、コンテナ内の `lifecycle_manager_navigation` が `CRITICAL FAILURE: SERVER behavior_server IS DOWN` を検知して全ノードの同期リセットを開始してしまう。
   - `launch:560-566` の待機上限が `150 × 0.01s = 1.5s` しかなく、Nav2 の lifecycle deactivate/cleanup 完了前に全プロセスへ `SIGKILL` が飛ぶ。また `kill -0` はゾンビプロセスを生存と誤認するため、終了済みでも上限まで待ち続ける場合がある。

#### 修正内容
1. **`launch` の `cleanup()` 改善**:
   - `LAUNCH_PID`（`meister_component_container`）を先に `SIGINT` 送信し、少し（例: 0.3s）先行させてから他の `ALL_PIDS`（`behavior_server`, `gz sim`, `rviz2` 等）へ `SIGINT` を送ることで、bond 異常検知の誤発火を抑止する。
   - graceful 終了待機ループの上限を `1.5s` → `5.0s`（例: `100 × 0.05s`）に延長し、生存判定にはゾンビを除外する `_pid_alive` を使用する。
   - `cleanup()` 内で `wait` により子プロセスを適切に回収し、`Killed` / `Aborted` のシェル出力が発生しない正常終了を目指す。
2. **`scripts/meister_fast_container.cpp` のシャットダウン安全性強化**:
   - `teardown()` の順序を見直す：
     1. まず `executor.cancel()` を呼ぶ。
     2. `wrappers` からノードを `executor.remove_node(...)` する。
     3. `rclcpp::shutdown()` 前に `lifecycle_manager` 系ノードが安全に停止できるか確認し、`wrappers` の破棄で例外や未 join スレッドが `std::terminate()` を起こさないよう、コンポーネント破棄順序（`LifecycleManager` を最初に破棄するか、生成順・逆順の影響）を検証して修正する。
     4. `rclcpp::on_shutdown` フック等で `executor.cancel()` を確実に行う。
   - 修正後は `./launch` がバイナリを自動再ビルド（`_ensure_fast_container`）するので、`MEISTER_LAUNCH_PROFILE=1` で起動→SIGINT を 2 ケース（正常起動後・ディスカバリ待ち中）でテストする。

#### 検証手順・完了条件
- 正常起動後（`nav2_ready: true` 後）に `SIGINT` を送り、5 秒以内に終了し、`Aborted`・`Killed`・`CRITICAL FAILURE` がログに出ず、残存プロセスが 0 件であること。
- 起動直後（2 秒後）に `SIGINT` を送っても `Aborted (core dumped)` が発生せずクリーン終了すること。

---

### T3 [P1]: 実機モードの Vision モデル不在クラッシュ防止と `pc_camera` ログ洪水対策

#### 対象ファイル
- `/home/so/Meister/ros/src/umeonigiri_vision/src/pc_camera_node.cpp`（63–118 行目付近）
- `/home/so/Meister/launch`（435–468 行目付近）
- `/home/so/Meister/ros/src/umeonigiri_autonomy/launch/real_robot.launch.py`（460–480 行目付近）または `/home/so/Meister/ros/src/umeonigiri_vision/launch/pc_vision.launch.py`

#### 現象と根本原因
1. 実機モード（`./launch`）で RKNN モデルも `yolov8n-320.onnx` も無い場合、`VISION_BACKEND=onnx`・`VISION_MODEL=""` のまま `detection_node` を起動し、`ERROR: モデルが見つかりません: .../yolov8n.onnx` で即座に異常終了する。シミュレーション側（`mapping_nav.launch.py:13-48`）はモデル存在チェックを行い、無い場合は `LogInfo` のみ出してノードを起動しない設計だが、実機側にはそのガードが無い。
2. `pc_camera_node.cpp:80, 104` でカメラ（`/dev/video0`）未接続時に 200ms ごと（毎秒 5 回）に `RCLCPP_ERROR(get_logger(), "open failed (backend=%d)", cv::CAP_V4L2)` を出力し続け、ターミナルログを埋め尽くす。

#### 修正内容
1. **`pc_camera_node.cpp`**:
   - 未接続時の再試行間隔を指数バックオフ（例: 500ms → 1s → 2s → 最大 5s、接続成功時にリセット）にする。
   - `OpenDevice()` 内のエラーログを `RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, ...)` 等でスロットリングし、対象デバイスパス（`device_.c_str()`）を含めて出力する。
2. **実機モードの ONNX モデル不在ガード**:
   - `pc_vision.launch.py`（または `real_robot.launch.py` の `OpaqueFunction`）で `backend == "onnx"` のとき、指定 `model_path` または既定候補（`yolov8n-320.onnx`, `yolov8n.onnx`）が存在するか確認し、見つからない場合は `detection_node` を起動せず `LogInfo` で取得手順（`ros2 run umeonigiri_vision download_model`）を表示する。
   - 同様に `camera_on` も検出ノードを起動しない場合の扱いを整理する（カメラ映像単体を Web UI で見たい要件があるなら `pc_camera` のみ維持、不要なら停止。要件に合わせて明示コメントを残す）。

#### 検証手順・完了条件
- カメラ・モデル未配置環境で `./launch`（`MEISTER_RVIZ=0 MEISTER_REAL_SCAN_WAIT=3`）を起動し：
  - `detection_node` のクラッシュログが出ず、案内メッセージのみ表示されること。
  - `pc_camera` の未接続ログが 5 秒に 1 回以下に抑えられること。

---

### T4 [P1]: `nav2_ready` 判定のレース条件修正

#### 対象ファイル
- `/home/so/Meister/ros/src/umeonigiri_webnav/src/nav_worker.cpp`（148–158 行目および `WaitUntilNav2Active()` 実装）

#### 現象と根本原因
- 実測ログ（`/tmp/meister_sim_localhost.log`）において、`1797889495.181` に `bt_navigator` が Active になった瞬間に `umeonigiri_webnav_workers` が `Nav2 が起動しました`（`nav2_ready: true`）を出力し、`./launch` が「起動完了！」を表示した。
- しかしその時点で `velocity_smoother`（`1797889495.283`）および `map_saver`（`1797889495.390`）はまだ未アクティブであり、`lifecycle_manager_navigation: Managed nodes are active` は `1797889495.493`（約 310ms 後）だった。
- 起動直後に Web UI や自動テストから自律移動コマンドを送ると、`velocity_smoother` 未アクティブにより `/cmd_vel` が流れないレース条件が発生する。

#### 修正内容
- `NavWorker::WaitUntilNav2Active()` の完了条件を、`bt_navigator/get_state == ACTIVE` 単独ではなく、以下いずれかに強化する：
  - **推奨**: `lifecycle_manager_navigation/is_active`（実機は `lifecycle_manager/is_active`）サービスが `true` を返すこと、または `bt_navigator` + `controller_server` + `planner_server` + `velocity_smoother` の全 `get_state` が `ACTIVE` であることを確認する。
  - 既存の単体テスト・結合テスト（`umeonigiri_webnav` の gtest）がモックするサービス名と衝突しないよう、既存テストも確認・更新する。

#### 検証手順・完了条件
- `./launch --sim grasp_arena` のログ上で、`umeonigiri_webnav_workers: Nav2 が起動しました` が `velocity_smoother` および `map_saver` の `Activating` より後に出力されること。
- `colcon test --packages-select umeonigiri_webnav` が全件 PASS すること。

---

### T5 [P1]: ビルド鮮度チェック追加と `ros/install/` 旧パッケージ整理

#### 対象ファイル
- `/home/so/Meister/launch`（60–80 行目付近）
- `/home/so/Meister/build`（クリーン対象の確認）
- ワークスペース上の残存ディレクトリ整理（`ros/install/meister_*`, `ros/install/ros2_*`, `ros/src/meister_vision/`）

#### 現象と根本原因
- 2026-12-21 21:39 の最新マージ（`1378691`）で `umeonigiri_serial_bridge`, `umeonigiri_autonomy`, `umeonigiri_webnav` が大幅更新されたが、`ros/install/` のビルド日時が `2026-12-21 14:24`（各パッケージは `12-15`）のままで、`./launch` は古いバイナリを無警告で起動していた。
- さらに `ros/install/` に旧名称 5 パッケージ（`meister_serial_bridge`, `meister_vision`, `meister_web_nav`, `ros2_autonomous_nav`, `ros2_ldlidar_d500`）が残存し、`AMENT_PREFIX_PATH`・`LD_LIBRARY_PATH`・`GZ_SIM_SYSTEM_PLUGIN_PATH` に混入し続けている。`ros/src/meister_vision/` も空ディレクトリとして残存。

#### 修正内容
1. `./launch` の起動初期に、`ros/src/` 配下の主要ソース（`*.cpp`, `*.hpp`, `*.py`, `*.yaml`, `*.sdf`, `*.xacro`）に `ros/install/setup.bash` より新しいファイルがある場合、`WARNING: ros/src に未ビルドの変更があります。先に ./build を実行してください。` と警告を出す軽量チェックを追加する（`find "$WS/src" -maxdepth 4 -newer "$WS/install/setup.bash" ... -quit` 等で数 ms 以内に収める）。
2. 旧パッケージ残骸（`ros/install/meister_*`, `ros/install/ros2_*`）が `ros/src/` に対応パッケージを持たない場合は削除（または `./build --clean` 相当で再構築）し、`ros/src/meister_vision/` が不要か `git status` / `git ls-files` で確認のうえ整理する。

#### 検証手順・完了条件
- `./build` 後に `.meister_launch_env_cache.sh` 内の `AMENT_PREFIX_PATH` / `LD_LIBRARY_PATH` に旧 5 パッケージが含まれないこと。
- `ros/src/` のファイルを `touch` して `./launch` を実行すると未ビルド警告が出ること。

---

### T6 [P2]: `MEISTER_WEBUI_PORT` の一貫対応

#### 対象ファイル
- `/home/so/Meister/launch`（308, 420, 659, 699, 714 行目）
- `/home/so/Meister/ros/src/umeonigiri_webnav/include/umeonigiri_webnav/webui_bind.hpp`
- `/home/so/Meister/ros/src/umeonigiri_webnav/src/umeonigiri_webnav_server.cpp`
- `/home/so/Meister/ros/src/umeonigiri_webnav/src/webnav_node.cpp`（コンポーネント版 `WebnavNode` が存在する場合）

#### 現象と根本原因
- `launch:308` の `warn_webui_missing()` だけが `MEISTER_WEBUI_PORT:-8088` を参照しており、`launch:659, 699` の `curl` ポーリングや `launch:420, 714` の表示は `8088` ハードコード。
- C++ 側も `constexpr int kWebUiPort = 8088;` で固定されており、`MEISTER_WEBUI_PORT` 環境変数や ROS パラメータを読んでいない。

#### 修正内容
1. `launch` 冒頭で `WEBUI_PORT="${MEISTER_WEBUI_PORT:-8088}"` を定義し、全 `curl` チェック・表示・`warn_webui_missing` で `${WEBUI_PORT}` を使用する。
2. `umeonigiri_webnav` 側で `MEISTER_WEBUI_PORT` 環境変数（有効範囲 1–65535、未指定・不正時は `kWebUiPort = 8088`）を読むヘルパー `ResolveWebUiPort()` を `webui_bind.hpp` に追加し、スタンドアロン版・コンポーネント版双方で使用する。

#### 検証手順・完了条件
- `MEISTER_WEBUI_PORT=8099 ./launch --sim grasp_arena` で `http://127.0.0.1:8099/api/status` が応答し、`起動完了！` まで到達すること。

---

### T7 [P2]: `/tmp/meister_*.sdf` のリーク・ランダム配置無効化、および `/dev/shm/sem.fastrtps_*` 掃除漏れ

#### 対象ファイル
- `/home/so/Meister/launch`（498–534 行目）
- `/home/so/Meister/ros/src/umeonigiri_autonomy/launch/simulation.launch.py`（83–125 行目）
- `/home/so/Meister/scripts/meister_fast_build.cpp`（870–881, 937–948 行目）

#### 現象と根本原因
1. `simulation.launch.py:114-121` が `tempfile.NamedTemporaryFile(..., delete=False)` で `/tmp/meister_grasp_arena_nominal_*.sdf` を毎回新規作成するが削除機構がなく、`/tmp` にファイルが溜まり続ける（実測 6 個残存）。
2. また、`launch` のプランキャッシュ（`PROCS_CACHE`）が一度生成した `/tmp/meister_grasp_arena_nominal_XXXX.sdf` のパスを固定で再利用するため、`grasp_arena` の 2 回目以降の起動では `_randomize_grasp_arena_objects()` が走らず、毎回同じ位置に固定される。
3. `scripts/meister_fast_build.cpp:874, 941` は `/dev/shm/fastrtps_*` のみ削除しており、FastDDS が残す `/dev/shm/sem.fastrtps_*`（実測 18 個残存）を取りこぼしている。

#### 修正内容
1. **`/tmp/meister_*.sdf` の管理**:
   - 決定論的ファイル名（例: `/tmp/meister_${WORLD}_${SUFFIX}_domain${ROS_DOMAIN_ID}.sdf`）にして上書き再利用するか、古い `/tmp/meister_${WORLD}_*.sdf` を生成前に掃除してリークを防ぐ。
   - `grasp_arena` で `randomize_objects=true` の場合に毎回ランダム配置したいなら、`PROCS_CACHE` の実行前に軽量な Python ワンライナー等で SDF のポーズだけ再生成するか、「キャッシュ時は固定配置（`MEISTER_RANDOMIZE_OBJECTS=1` で再生成）」と仕様を明文化する。
2. **`scripts/meister_fast_build.cpp` の SHM 掃除拡張**:
   - `std::strncmp(ent->d_name, "fastrtps_", 9) == 0 || std::strncmp(ent->d_name, "sem.fastrtps_", 13) == 0` として孤立セマフォも安全に掃除する（既存の `!other_ros_alive` ガードは維持）。

#### 検証手順・完了条件
- `./launch --sim grasp_arena` を 3 回起動・終了しても `/tmp/meister_*.sdf` が増え続けないこと。
- 他 ROS プロセスが無い状態で `./kill.sh` 実行後、`/dev/shm/sem.fastrtps_*` が 0 件になること。

---

### T8 [P2]: URDF / Gazebo 警告・起動メッセージ整合性・Webnav テストハング調査

#### 対象ファイル
- `/home/so/Meister/ros/src/umeonigiri_description/urdf/`（`arm_camera.xacro`, `camera.xacro`, `gazebo.xacro`, `lidar.xacro`, `virtual_arm.urdf.xacro` 等）
- `/home/so/Meister/launch`（710–722 行目）
- `/home/so/Meister/ros/src/umeonigiri_webnav/test/`（`test_teleop_routes`, `test_command_routes`）

#### 現象と根本原因
1. Gazebo 起動ログに以下が出力されている：
   - `XML Element[gz_frame_id], child of element[sensor], not defined in SDF`（3 件: `imu_sensor`, `lidar`, `arm_camera`）。SDF 1.9+ / Gazebo Harmonic での正しいタグ配置（`<ignition_frame_id>` / `<gz_frame_id>` の SDF バージョン宣言や `<frame_id>` 対応）を確認・整理する。
   - `Msg [NameManager::issueNewName] ... The name [fixed] is a duplicate` / `[body:collision] is a duplicate`（4 件）。URDF 内で無名または重複名の `<collision>` / fixed joint がある。
2. `launch:715` が `with_arm=true`（既定）時にも「画像認識: `/detection_image`をRVizで確認」と表示するが、既定では `with_yolo=false` のため `detection_node` は起動していない。`with_arm` / `with_yolo` の状態に応じた正確な案内に揃える。
3. 環境調査時に `build/umeonigiri_webnav/test_teleop_routes` と `test_command_routes` が 1 日以上ハングした状態で残存していた。`colcon test --packages-select umeonigiri_webnav` を実行し、teardown 時のデッドロック（`httplib::Server::stop()` や `rclcpp::shutdown()` 待ち）が再現するか確認・修正する。

#### 検証手順・完了条件
- Gazebo 起動時の `issueNewName` 重複警告が 0 件になること。
- `colcon test --packages-select umeonigiri_webnav` が 30 秒以内にハングせず完了し、テストプロセスが残存しないこと。

---

## 4. 推奨実装順序

1. **Step 1（P0・最優先）**: **T1**（`launch` の `ROS_AUTOMATIC_DISCOVERY_RANGE` 修正）→ まず素の `./launch --sim grasp_arena` が 100% 起動するようにする。
2. **Step 2（P0）**: **T2**（`launch` の `cleanup()` 改善 + `meister_fast_container.cpp` のシャットダウン修正）→ SIGINT でクラッシュも `SIGKILL` も起きない状態にする。
3. **Step 3（P1）**: **T5**（旧パッケージ掃除 & `./build` 再ビルド & 未ビルド警告）→ 最新コードが確実に動く基盤を整える。
4. **Step 4（P1）**: **T4**（`nav2_ready` レース条件修正）と **T3**（実機モードのモデル不在ガード・`pc_camera` ログ抑制）。
5. **Step 5（P2）**: **T6**（`MEISTER_WEBUI_PORT` 一貫対応）→ **T7**（`/tmp` SDF & `/dev/shm` 掃除）→ **T8**（URDF 警告・案内文言・webnav テストハング確認）。

---

## 5. 最終受け入れチェックリスト

すべての修正を worktree 内で完了した後、以下をすべて実行し実測結果を記録すること：

- [ ] `./build` がエラーなしで完了する
- [ ] `cd ros && colcon test --packages-select umeonigiri_webnav umeonigiri_serial_bridge umeonigiri_autonomy && colcon test-result --verbose` がハングせず全件 PASS する
- [ ] 環境変数上書きなしで `./launch --sim grasp_arena` を実行し、15 秒以内に `nav2_ready: true`・`起動完了！` に到達する
- [ ] 上記の起動中に `curl -sf http://127.0.0.1:8088/api/status`, `/api/pose`, `/api/map`, `/api/arm/status` がすべて HTTP 200 を返す
- [ ] `SIGINT`（Ctrl+C）で 5 秒以内に終了し、`Aborted`・`Killed`・`CRITICAL FAILURE` が出ず、残存プロセスが 0 件である
- [ ] `./launch --sim dynamic_obstacle`（`MEISTER_GUI=0 MEISTER_RVIZ=0`）も同様に起動・クリーン終了する
- [ ] 実機モード `./launch`（`MEISTER_RVIZ=0 MEISTER_REAL_SCAN_WAIT=3`、ハード未接続）で `detection_node` がクラッシュせず、`pc_camera` のログ洪水が起きず、SIGINT でクリーン終了する
- [ ] `MEISTER_WEBUI_PORT=8099 ./launch --sim grasp_arena` でポート 8099 の Web UI が応答する
- [ ] `git diff main...HEAD` をレビューし、不要なデバッグログや一時ファイルが混入していないことを確認する

---

## 6. 実装結果（2026-12-22 反映・プッシュ済み）

- **T1 修正済み**: `launch` は ROS 2 Jazzy の `setup.bash`（既定 `SUBNET`）やキャッシュに影響されず `MEISTER_DISCOVERY_RANGE` 未指定時は必ず `LOCALHOST` を設定。`build` / `launch` の環境キャッシュ生成からも `ROS_AUTOMATIC_DISCOVERY_RANGE` を除外し、非対話シェルで `complete` が無い環境でもキャッシュ生成が失敗しないよう `set -o pipefail` に変更。起動時に DDS 設定を表示。
- **T2 修正済み**: `launch` の `cleanup()` はコンテナへ先に SIGINT を送って 0.3 秒リードし、ゾンビを除外して最大 5 秒待機。`scripts/meister_fast_container.cpp` は rclcpp 既定のシグナルハンドラを使わず、LifecycleManager を先に生成して pre-shutdown コールバック順を保証。全ノードの wrapper 参照を保持したまま `rclcpp::shutdown()` で Nav2 の preshutdown を正常実行し、`_exit()` で終了する（rclcpp shutdown 後の `CallbackGroup` 破棄クラッシュを回避）。
- **T3 修正済み**: `pc_vision.launch.py` で ONNX モデル不在時は `detection_node` を起動せず `LogInfo` を出力。`pc_camera_node.cpp` は未接続時に指数バックオフ（最大 5 秒）＋5 秒スロットル警告に変更。実機モードの `launch` 表示もモデル有無に合わせて修正。
- **T4 修正済み**: `nav_worker.cpp` は `bt_navigator` active に加え `lifecycle_manager_navigation/is_active`（実機は `lifecycle_manager/is_active`）を待つ。起動ログで「Managed nodes are active」の後に「Nav2 が起動しました」が出ることを確認。
- **T5 修正済み**: `launch` に `ros/src` が `ros/install/setup.bash` より新しい場合の未ビルド警告を追加。作業後にメインの旧 `ros/install/meister_*` / `ros2_*` と `ros/src/meister_vision` を整理。
- **T6 修正済み**: `launch` の全 8088 参照とヘルスチェックを `WEBUI_PORT` に統一。`umeonigiri_webnav` に `ResolveWebUiPort()`（`MEISTER_WEBUI_PORT` 1..65535、不正値は 8088）を追加し、単体テストを追加。
- **T7 修正済み**: `simulation.launch.py` の一時 SDF を `/tmp/meister_<world>_<suffix>_d<domain>.sdf` に固定し古いコピーを掃除（ランダム配置はプランコンパイル時のみ反映される旨をコメント化）。`meister_fast_build.cpp` の SHM 掃除に `sem.fastrtps_*` を追加。
- **T8 修正済み**: URDF の無名 collision に一意名を付与し、`grasp_arena.sdf` / `arm_grasp_world.sdf` の把持対象 3 モデルの link/collision 名と `virtual_arm.urdf.xacro` の `child_link` をモデル別一意名に変更（DART `issueNewName` 警告 4 件→0 件）。`launch` の画像認識案内を `with_yolo` / 実機 backend に応じて修正。`umeonigiri_webnav` の全テストは単体・並列とも正常終了（ハング再現なし）。
- **残課題（上流由来）**: Gazebo 起動時に出る `gz_frame_id` 3 件の `Utils.cc:132` 警告は sdformat14 が `gz_frame_id` を SDF 仕様外としてコピーする既知の挙動（`gz-sensors` が利用するため削除不可）。
- **最終検証**: `BUILD_TESTING=ON ./build` 成功、`colcon test` 全 652 テスト PASS、`./launch --sim grasp_arena` 起動→API→SIGINT クリーン終了、`MEISTER_WEBUI_PORT=8099` 動作確認、実機モード（ハード未接続）でモデルガード・カメラログ抑制・クリーン終了を確認。
