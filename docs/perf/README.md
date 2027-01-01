# Performance & Accuracy Benchmark Index (`docs/perf/`)

Orange Pi 5 Max (RK3588) 実機および Gazebo シミュレーション環境（`grasp_arena`・`lite`・llvmpipe 等）での性能・精度・安定性の実測記録一覧です。測定環境は各レポートのヘッダを参照してください（実機は Orange Pi 5 Max / RK3588、シミュレーションは Gazebo 上での計測です）。

測定ログなどの生データは `docs/perf/logs/`、評価用の静止画は `bus.jpg`・`person_dog_horse.jpg`、評価・計測スクリプトは `.py` として同ディレクトリに保管されています。判定語彙は [AGENTS.md](../../AGENTS.md) §7 (R10) に準拠します。

> **注意（HW-GL 結論の撤回）**: [2026-12-14-orangepi5max-bottleneck-audit.md](2026-12-14-orangepi5max-bottleneck-audit.md) の hardware GL による Sim RTF 0.605→0.965 / RViz -74.1% という計測は、描画内容と LiDAR の正しさを検証していなかったため 2026-12-29 に撤回されました。再計測では Panfrost GL 3.3 の hardware モードで Gazebo カメラ画像が破損し、`/scan` が ~0.36–0.47 m の自己反射に崩壊、SLAM 地図が縮小して Nav2 が計画不能になっています。aarch64 では `software` が既定で、hardware は `MEISTER_GL=hardware` 明示時のみです（詳細は [pitfalls P13](../pitfalls.md)）。

## レポート一覧

最新日付順。日付は各レポートの実施日・測定日に基づきます。

| ファイル | 日付 | 対象 | 主な結論/内容 |
|---|---|---|---|
| [2026-12-30-vision-accuracy-opt.md](2026-12-30-vision-accuracy-opt.md) | 2026-12-30 | 実機画像認識パイプライン 根本最適化 A/B 実測（Orange Pi 5 Max） | `yolo11m-hybrid-zoo.rknn` (2w) + Core 2 非同期 `FastSAM-x_640x352.rknn` (4Hz/専用トラッカー) + 背景/辺/角/入れ子/反射除外 + モーメント重心 + 適応デッドゾーン平滑化 + Lab 軽量化。ライブ 14.76 Hz・遅延 max 750→295 ms (2.5×)・重複 0・モニター縁/網棚/照明反射/カメラ枠消滅・`vision_grasp` CPU 9.3–14.4%、473/473 PASS |
| [2026-12-30-real-lidar-camera-opt.md](2026-12-30-real-lidar-camera-opt.md) | 2026-12-30 | 実機 LD-D500 + EMEET SmartCam C960 最適化 A/B 計測（Orange Pi 5 Max） | 引数なし `./launch` の LD-D500 自動検出。全体 CPU 19.7→7.2%、A76 90.8→21.6%、MJPEG 時 4 コンテナ 204.5→67.5% (`vision_grasp` 66.7→5.7%)、`/detections` max 遅延 12,289→164 ms (75×)、検出ノイズ 19.86→4.97 個/frame、帯域 13.75→5.47 MB/s、`/scan` 有効率 19.0→66.7%、`slam_toolbox` ドロップ 0 回、診断 `WARN disconnected` 修正 |
| [2026-12-29-sim-bottleneck.md](2026-12-29-sim-bottleneck.md) | 2026-12-29〜30 | シミュレーション ボトルネック調査・改善（Orange Pi 5 Max, `grasp_arena`・`lite`・llvmpipe） | arm_camera 640×360@6Hz の描画が gz server をブロック（/stats stall 3.2/s・42% wall、RTF 0.55–0.65）。rate=2 で 0.82–0.89、arm=false で 0.85–1.00。GUI/RViz 既定オフは CPU 691→409%・~0.8GB 減で RTF +0.03–0.10。lite を 320×240@4 に軽量化し実測: RTF 0.71–0.84（idle 0.711、look_floor 0.786/0.842）で目標 0.9 には未達、実効カメラ 3.0–3.5fps、把持回帰は ★要確認★。build の per-package job budget は A/B で new 573.60s vs old 536.26s（約 7% 遅い）のため revert |
| [2026-12-22-autonomy-100x-1pct-load.md](2026-12-22-autonomy-100x-1pct-load.md) | 2026-12-22 | 自動走行 精度100倍・負荷1/100 実装・計測レポート | 衝突判定 65,700→650 checks/s (101×)、LiDAR 44.4→24.5 µs/scan、R1 分割、3 コンテナ分離、基線 JSON `docs/perf/logs/baseline_e52b468_*.json` |
| [2026-12-21-quality-100x-implementation.md](2026-12-21-quality-100x-implementation.md) | 2026-12-21 | Quality-100x 実装記録（プロトコル v2・FOC 安全機構・自律走行・CI） | Protocol v2 (`0xA5 0x5A` + CRC-8/MAXIM + Seq, 4WS) と FOC バイナリプロトコル (`0xAA 0x55`)、STS3235 burst telemetry、FOC 安全プリミティブ（電力プロファイル・I²t ガード）を実装。Unity 62/43 ケース PASS、`umeonigiri_serial_bridge` 12 gtest スイート 100% PASS、CI `--fast` PASS。STS3235 の符号解釈・実機アーム把持・フル ESP32 書き込み・Gazebo S1–S4 実機評価は ★要確認★ / ✗ 未検証 |
| [2026-12-14-orangepi5max-bottleneck-audit.md](2026-12-14-orangepi5max-bottleneck-audit.md) | 2026-12-14 | Orange Pi 5 Max 実機ボトルネック徹底計測・最適化監査 | `score_sum` 95.2% セル破棄バグ修正（小物体検出 4 倍）、`yolo_grasp_node` CPU 57.8%→26.4% (-54.3%)、WebUI AIスロップ 10→0。HW GL の Sim RTF 0.605→0.965 / RViz -74.1% は 2026-12-29 訂正で撤回（Panfrost HW GL は描画破損・LiDAR 崩壊のため aarch64 は software 既定、hardware は `MEISTER_GL=hardware` 明示時のみ・[pitfalls P13](../pitfalls.md)） |
| [accuracy-cpu-25hz.md](accuracy-cpu-25hz.md) | 2026-11-26 | 固定 25Hz・高精度検出・CPU <= 40% | `yolov8n-zoo.rknn` + `conf=0.45` で 24.7Hz・検出ノード CPU 32.3–32.6%・GT 7/7 検出 (0 FP) |
| [real-camera-30fps.md](real-camera-30fps.md) | 2026-11-26 | 実カメラ入力での 30Hz 検出達成（RK3588） | USB カメラ実入力上限 25fps の裏付けと、30Hz 固定パブリッシュスケジューラの挙動記録 |
| [more-objects-detection.md](more-objects-detection.md) | 2026-11-26 | より多くの物体検出（混雑シーン COCO サブセット） | `yolov8s-zoo.rknn` への切替で混雑シーン 537 GT の Recall が 21.0% → 38.0% に改善（25Hz / ~16% CPU）。ただし混雑シーンでは約 60% を取りこぼす |
| [stable-drive-accurate-vision.md](stable-drive-accurate-vision.md) | 2026-11-26 | 自律走行安定化 + 30fps 高精度検出の同時達成（Round 3） | 6/6 ゴール到達・走行中 33.6Hz（0 ギャップ / 258.6s）・RTF 中央値 0.897–0.950 を実測 |
| [arm-cam-live-detections.md](arm-cam-live-detections.md) | 2026-11-25 | 非空検出（クラス名付き）>= 28Hz + ヘッドレス SLAM | テストターゲット (`vision_target:=true`) を用いた非空 `/detections` 継続パブリッシュの実測記録。実機アームカメラ認識は Needs Verification |
| [arm-cam-30fps-slam.md](arm-cam-30fps-slam.md) | 2026-11-25 | アームカメラ 30fps 検出 + ヘッドレス SLAM 並列ベンチマーク | `arm_vision_slam.launch.py` で RTF >= 0.8 を維持しつつ 30fps 級 NPU 推論を実測（`/detections` 39.1 Hz だが空配列） |

## ガイド

| ファイル | 日付 | 対象 | 主な結論/内容 |
|---|---|---|---|
| [orangepi5max-tuning.md](orangepi5max-tuning.md) | 日付なし | Orange Pi 5 Max (RK3588) 自律走行・アームビジョン調整ガイド | マッピング / ローカライゼーション / 低 CPU フォールバック起動モードとチューニング指針 |

## 関連スクリプト

| スクリプト | 用途 |
|---|---|
| `measure_static_accuracy.py` | 静止画（`bus.jpg`, `person_dog_horse.jpg`）での既知物体回帰（クラス精度・IoU・`conf` 閾値スイープ評価） |
| `evaluate_coco_subset.py` | COCO val2017 混雑サブセット（11枚 / 537 GT、公式 GT ボックス）での Recall 評価 |
| `measure_rtf.py` | `/clock` から固定実時間窓の Gazebo RTF を計測 |
| `capture_arm_image.py` | アームカメラ 1 フレームを PNG 保存し輝度統計を出力 |
| `capture_detections.py` | `/detections` の最初の 1 メッセージを YAML としてダンプ |
| `capture_detections_live.py` | ライブ `/detections` を一定時間記録し非空結果を要約（生ログは `docs/perf/logs/`） |
| `drive_in_view.py` | 固定ビジョンターゲット前を緩やかに往復走行し、長時間 in-view 計測を行う |
| `record_stable_drive.py` | 走行セッション（`/detections`・`/arm_camera/image_raw`・`/cmd_vel`・`/clock`）を JSONL で記録 |
| `summarize_bag.py` | `ros2 bag record` で記録した走行 rosbag2 を集計し、画像ベースの可視性判定で検出連続性を評価 |
| `summarize_stable_drive.py` | `record_stable_drive.py` の JSONL を集計し、画像ベースの可視性判定で検出連続性を評価 |

## 成果物

- **評価用静止画**: `bus.jpg`, `person_dog_horse.jpg`（`measure_static_accuracy.py` の既知物体回帰で使用）
- **生ログ・計測結果**: `docs/perf/logs/`（RTF 計測、ライブ検出ログ、走行バッグ・JSONL 集計、基線 JSON `baseline_e52b468_*.json` など）
