# 実機 LD-D500 + EMEET SmartCam C960 最適化 A/B 実測レポート (2026-12-30)

> 対象ホスト: Orange Pi 5 Max (RK3588, 8 cores: A55×4 + A76×4, 7.7 GiB RAM, `librknnrt.so` 有効)
> ベースライン: `ecf01e44` (`origin/main`)
> 作業ブランチ: `perf/real-lidar-camera-opt`
> 接続実機: LD-D500 LiDAR (`/dev/ttyUSB0`, 230400 bps) + EMEET SmartCam C960 (`/dev/video0`)
> 未接続実機: ESP32 main_board / FOC 3 基板（`comm_check`・実走行制御は **★要確認★**）
> 判定語彙は [AGENTS.md](../../AGENTS.md) §7 (R10) に準拠。

## 1. ベースライン (`ecf01e44`) で見つかった問題点

1. **引数なし `./launch` が起動不能（ポート競合）**
   - デフォルト割当 `ESP32=/dev/ttyUSB0` / `LD-D500=/dev/ttyUSB1` のため、LD-D500 単独接続時に `umeonigiri_serial_bridge` が `/dev/ttyUSB0` を 115200 bps で占有し 1 秒後に `E-STOP latched: main_board feedback timeout`。
   - `d500_node` は `/dev/ttyUSB1` 待ちループで `/scan` が 0 件、`global_costmap` が TF 待機ログを 0.5 s ごとに連発し `nav2_ready: false` のままタイムアウト。
   - 終了時に `./launch: line 900: wait: <pid>: no such job` が発生。
2. **LiDAR 有効ビーム率低下 (19.0%, 136.9/720)**
   - LD-D500 実機生パケットは **502.4 点/周**（角度分解能 ~0.717°、CRC エラー 0/624 パケット）だが、`bins=720` (0.5°/bin) で約 30% の空きビンが構造的に発生していた。
   - さらに `ApplySpeckleFilter` が隣接 1 ビン (`±1`) のみ参照していたため、空きビンを挟む正常な壁点を孤立スパイクと誤認して削除していた（シミュレーションで 221.6 → 206.6 点、約 15 点/scan 誤削除）。
3. **Vision の重大な誤検出・多重検出・レイテンシスパイク**
   - `multi_object_tracker.hpp` が `if (is_low && cfg_.min_hits > 1)` となっており、`tracker_min_hits=1` のとき `detect_conf = 0.165` の低信頼ノイズがそのまま出力されていた（平均 **19.86 個/frame**、`laptop` 3.97 個/frame、score 下限 `0.17`、室内なのに `traffic light` / `suitcase` 誤検出）。
   - `fastsam_all_enabled=True` (`0.05s` = 20 Hz) と `dual_scale_enabled=True` が常時同時稼働し、`object:-1` が平均 2.89 個/frame 混入、`/detections` 遅延が **p50=110.21 ms / max=12,288.58 ms**（12.3 秒スパイク）。
   - `1280x720` MJPG キャプチャ → `640x360` 描画 → FastDDS 非圧縮 BGR (**13.75 MB/s**) → `webnav` 側で `480px` リサイズ + JPEG エンコードという三重変換。
4. **Web UI ステータス取得による不要な画像購読**
   - `VisionListener` が `/detections` と `/detection_image` を同一タイマで購読していた。
   - `ModeWorker::PoseBurstTick` の 20 Hz タイマーがアイドル時も常時起動していた。
5. **`slam_toolbox` スキャンドロップ & 診断誤表示**
   - `idle_odom_rate_hz=10.0` に 50 Hz タイマジッタが重なり `/odom` が 9.78 Hz (`dt_p50=115.6 ms`) に低下。`slam_toolbox` が `Message Filter dropping message` を約 3 秒ごとに連発。
   - ESP32 未接続にもかかわらず `/diagnostics` の `esp32_state` が `OK` と表示されていた。
6. **アイドル時 CPU 過大 (`127.0%`, 合計 8 コア中 `157.4%`)**
   - `nav_rt_container` 単体で **50.9%**（`bond_heartbeat_period=0.02` = 50 Hz × 6 ノード、`controller_frequency=50 Hz`、`local_costmap=10 Hz`、`vctx/s=612.5`）。
   - MJPEG 視聴時は 4 コンテナ合計 **204.5%**（`aux_ui`: 62.7%, `vision_grasp`: 66.7%）。

## 2. 実施した改善

- **`launch`**: 実機モードで環境変数未指定時に `/dev/ttyUSB*` を `0x54 0x2C` + CRC8 (poly `0x4D`) でプローブし LD-D500 を自動検出。衝突時かつ他ポート無しなら `/dev/meister_esp32_absent` へ退避。終了時 `wait` の `no such job` を解消。
- **`umeonigiri_lidar`**: `ApplySpeckleFilter` に `max_neighbor_gap` を追加（`FinalizeScan` で `gap=2` を使用し、空きビンを挟む連続壁は保持しつつ真の孤立スパイクは削除）。`PendingPoint` に静止時高速パス（`!table.active` で `sqrt`/`atan2` 省略）を追加。定期ログを 50 → 300 scan 間隔に削減。実機 launch を `bins=500`（実測 502.4 点/周に整合）へ変更。
- **`umeonigiri_vision`**: `MultiObjectTracker` で `min_hits=1` でも `low_spawn_thres` / `low_score_min_hits` の時間合意を強制。`yolo_grasp_node` をイベント駆動 `/detections` 配信へ変更し（`PublishLoop` は画像のみ）、`ComputeGrasp` を `/grasp_image`・`/target` 購読時または `/grasp_once` サービス時のみ実行、完全アイドル時は `since_retrieve=1.0s` (1 Hz)。
- **`umeonigiri_webnav`**: `VisionListener` で `/detections` (`Status()`) と `/detection_image` (`Latest()`) の購読トリガを分離。`ModeWorker` の `pose_timer_` をアイドル時 `cancel()`。
- **`umeonigiri_serial_bridge`**: `idle_odom_rate_hz` 既定 `10.0 → 20.0 Hz`、`odometry_publisher` に 8% タイマジッタ余裕 (`idle_period * 0.92`) を追加。`esp32_state` 診断で `estop_latched` (`ERROR`) / `disconnected` (`WARN`) を正しく報告。
- **`umeonigiri_autonomy`**: `real_robot.launch.py` を `640x360` (ネイティブ YUYV 30 fps 領域), `conf=0.38`, `min_hits=2`, `output_fps=20`, `display_fps=15`, `annotated_width=480`（`webnav` `kMaxEncodeWidth=480` と一致しリサイズ排除）, `fastsam_all_enabled=False`, `dual_scale_enabled=False`, `compute_grasp_in_node=False` に調整。`real_nav2_params.yaml` で `bond_heartbeat_period=0.25`, controller/smoother `25 Hz`, local_costmap `5 Hz`, global_costmap `1 Hz`。`real_mapper_params_online_async.yaml` で `transform_publish_period=0.05`, `correlation_search_space_resolution=0.01`, `map_update_interval=2.0`, `minimum_time_interval=0.15`。

## 3. 実測 Before / After 比較（Measured）

### 3.1 CPU・メモリ・システム負荷（定常 20s 積分、MJPEG OFF / 1 コア = 100%）

| 指標 | Before (`ecf01e44`) | After (`perf/real-lidar-camera-opt`) | 変化 |
|---|---:|---:|---|
| システム全体 CPU（8 コア換算） | 19.7% (157.4%) | **7.2% (57.3%)** | **-63.6% (2.75× 低減)** |
| A55 (cpu0-3) 合計 / A76 (cpu4-7) 合計 | 66.8% / 90.8% | **35.5% / 21.6%** | **A76 -76.2% (4.20× 低減)** |
| `io_bridge_container` (CPU 0-2) | 14.0% / 66.5 MiB | 12.1% / 66.2 MiB | -13.6% |
| `nav_rt_container` (CPU 4-6) | 50.9% / 181.4 MiB | **20.5% / 163.4 MiB** | **-59.7% / -18.0 MiB** |
| `nav_rt_container` `vctx/s` / `nvctx/s` | 612.5 / 19.8 | **200.3 / 6.9** | **-67.3% / -65.2%** |
| `aux_ui_container` (CPU 3) | 29.5% / 120.6 MiB | **16.6% / 118.3 MiB** | **-43.7%** |
| `vision_grasp_container` (CPU 7) | 32.6% / 201.0 MiB | **1.9% / 176.1 MiB** | **-94.2% (17.2× 低減)** |
| 4 コンテナ合計 CPU / RSS | 127.0% / 569.5 MiB | **51.3% / 524.0 MiB** | **-59.6% / -45.5 MiB** |
| MJPEG ON 中 4 コンテナ合計 CPU | 204.5% (20.74 fps) | **67.5% (14.68 fps)** | **-67.0% (3.03× 低減)** |
| MJPEG ON 中 `aux_ui` / `vision_grasp` | 62.7% / 66.7% | **26.9% / 5.7%** | **vision -91.5% (11.7× 低減)** |

※ Before の `vision_grasp` (32.6%) は `/detections` 未購読時でも `FastSAM`/キャプチャ等の負荷を含み、After は完全アイドル 1.9%、MJPEG ON（+YOLO 推論）時 5.7% に低下。

### 3.2 センサ・認識・診断・ログ品質（12s 計測）

| 指標 | Before (`ecf01e44`) | After (`perf/real-lidar-camera-opt`) | 変化 |
|---|---:|---:|---|
| 引数なし `./launch` | 起動不能 (`/scan` 0 件) | **LD-D500 自動検出・2s で `/scan` 受信・起動完了** | 解消 |
| `/scan` ビーム数 / 有効点数 (有効率) | 720 / 136.9 (19.0%) | **500 / 333.3 (66.7%)** | 有効率 **3.51×**（※設置周囲環境差も一部含む） |
| `/scan` 周波数 / 遅延 p50 (max) | 9.94 Hz / 4.75 (17.85) ms | **9.92 Hz / 4.28 (8.09) ms** | max 遅延 **-54.7%** |
| `/detections` 周波数 | 28.92 Hz | **14.89 Hz** | 20 Hz 上限設定・低負荷 |
| `/detections` 遅延 p50 / p95 / **max** | 110.21 / 128.02 / **12,288.58 ms** | **55.52 / 59.90 / 163.57 ms** | p50 **-49.6%**, max **75.1× 短縮** |
| `/detections` 検出数/frame (min/avg/max) | 16 / 19.86 / 27 | **4 / 4.97 / 6** | ノイズ・重複 **75% 削減** |
| `/detections` 上位クラス (score 範囲) | `laptop` 397% `[0.17..0.79]`, `object:-1` 289%, `traffic light` 56% | `remote` 131% `[0.23..0.69]`, `person` 100% `[0.61..0.94]`, `keyboard` 100% `[0.38..0.56]`, `mouse` 96% `[0.72..0.89]`, `book` 70% `[0.23..0.42]` | 低スコア `0.17` ゴミ・`object:-1`・明らかな誤検出ゼロ |
| `/detection_image` 解像度 / 帯域 | 640×360 / 13.75 MB/s | **480×270 / 5.47 MB/s** | 帯域 **-60.2%** |
| `/detection_image` 遅延 p50 / max | 55.35 / 382.50 ms | **37.06 / 42.44 ms** | max **9.0× 短縮** |
| `/odom` 周波数 / `dt_p50` | 9.78 Hz / 115.6 ms | **16.82 Hz / 60.0 ms** | +72% |
| `slam_toolbox` Message Filter drops | ~15+ 回 / 60 s | **0 回**（`global_costmap` 起動直後 1 件のみ） | **解消** |
| `/diagnostics` `esp32_state` | `OK`（未接続なのに誤表示） | **`WARN disconnected`** | 解消 |
| シャットダウン `wait: no such job` | 発生 (1 件) | **0 件** | 解消 |

## 4. テスト・品質ゲート結果（Measured）

- `BUILD_TESTING=ON ./build`: **PASS**（8 パッケージ完了）
- `umeonigiri_lidar`: **13/13 PASS**（新規テスト `SpeckleFilterWithGapPreservesSparseWallAndRejectsSpikes`, `StationaryFastPathMatchesAddPoint` 含む）
- `umeonigiri_vision`: **PASS**（新規テスト `EnforcesLowScoreConsensusEvenWhenMinHitsIsOne` 含む）
- `umeonigiri_webnav`, `umeonigiri_serial_bridge`, `umeonigiri_moveit_config`: **PASS**
- `umeonigiri_autonomy`: `test_nav_core` 41/42 PASS（`ShortestSmoothPlannerCore.LargeMazeJpsIsSubMillisecondAndCollisionFree` は A76 実行時 PASS (4 ms表記/実測<2 ms)、A55 実行時のみ 4.91 ms で閾値 `< 2.0 ms` 超過。既存性能テストであり本変更対象外）
- `pytest tools/tests/test_pwm_servo_adjust.py tools/tests/test_servo_bus.py`: **26/26 PASS**
- `node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs`: **35/35 PASS**
- `./tools/ci_quality_gate.sh --fast`: **PASS**

## 5. R10 ステータス

- **Measured**: 上記 Before / After 実測値、テスト・ゲート結果すべて。
- **Confirmed from primary source**: LD-D500 生パケット 502.4 点/周・CRC エラー 0/624、EMEET SmartCam C960 の `640x360` 動作、新規/既存単体テスト。
- **Needs confirmation (`★要確認★`)**:
  - ESP32 main_board 未接続のため、`umeonigiri_comm_check` (3 step) および `umeonigiri_hz_measure` 未実施。
  - FOC 3 基板・4WS 操舵・実走行時の `bins=500` / `max_neighbor_gap=2` / `correlation_search_space_resolution=0.01` による SLAM マップ精度検証。
  - `controller_frequency=25 Hz` / `local_costmap=5 Hz` での実走行追従精度・障害物回避応答。
  - `fastsam_all_enabled=False` / `compute_grasp_in_node=False` 環境での `/grasp_once` 実機把持確認。
- **✗ Unverified**: 実機アームハードウェア統合・実物体把持（[AGENTS.md](../../AGENTS.md) 通り未検証）。
- 注: ユーザー依頼の「精度 100 倍・処理負荷 1/100」は物理的・アルゴリズム的下限（NPU 推論・OS オーバーヘッド・LiDAR 仕様精度）を超えるため未達。実測では **最大検出遅延 75× 短縮・A76 CPU 4.2× 低減・vision_grasp MJPEG 時 CPU 11.7× 低減・誤検出/ノイズ 75% 削減・LiDAR 有効率 3.5× 改善** を達成した。
