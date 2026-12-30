# Performance & Accuracy Benchmark Index (`docs/perf/`)

Orange Pi 5 Max (RK3588) および Gazebo シミュレーション環境での性能・精度・安定性の実測記録一覧です。測定ログやスクリプトは同ディレクトリおよび `docs/perf/logs/` に保管されています。

## レポート一覧

| ファイル | 対象・概要 | 主な記録・結論 |
|---|---|---|
| [2026-12-30-vision-accuracy-opt.md](2026-12-30-vision-accuracy-opt.md) | 実機画像認識パイプライン 根本最適化 A/B 実測（2026-12-30 / Orange Pi 5 Max） | `yolo11m-hybrid-zoo.rknn` (2w) + Core 2 非同期 `FastSAM_S.rknn` (0.25s) + `640x360` YUYV 採用。Cross-Class NMS・クラス投票＆適応平滑化トラッカー・低照度補正・Lab/周期平滑化把持推定を実装。ライブ異クラス重複 144→3 (-97.9%)、クラス切替 58→1 (-98.3%)、静止中心/サイズジッタ -52.7%/-57.9%、オフライン高信頼検出 +75.9%、暗所把持抽出 95→119/120、14.73 Hz / `vision_grasp` CPU 13.9% |
| [2026-12-30-real-lidar-camera-opt.md](2026-12-30-real-lidar-camera-opt.md) | 実機 LD-D500 + EMEET C960 最適化 A/B 計測（2026-12-30 / Orange Pi 5 Max） | 引数なし `./launch` の LD-D500 自動検出。全体 CPU 19.7→7.2%、A76 90.8→21.6%、MJPEG 時 4 コンテナ 204.5→67.5% (`vision_grasp` 66.7→5.7%)、`/detections` max 遅延 12,289→164 ms (75×)、検出ノイズ 19.86→4.97 個/frame、帯域 13.75→5.47 MB/s、`/scan` 有効率 19.0→66.7%、`slam_toolbox` ドロップ 0 回、診断 `WARN disconnected` 修正 |
| [2026-12-29-sim-bottleneck.md](2026-12-29-sim-bottleneck.md) | シミュレーション ボトルネック調査・改善（2026-12-29〜30 / Orange Pi 5 Max, `grasp_arena`・`lite`・llvmpipe） | arm_camera 640×360@6Hz の描画が gz server をブロック（/stats stall 3.2/s・42% wall、RTF 0.55–0.65）。rate=2 で 0.82–0.89、arm=false で 0.85–1.00。GUI/RViz 既定オフは CPU 691→409%・~0.8GB 減で RTF +0.03–0.10。lite を 320×240@4 に軽量化し実測: RTF 0.71–0.84（idle 0.711、look_floor 0.786/0.842）で目標 0.9 には未達、実効カメラ 3.0–3.5fps、把持回帰は ★要確認★。build の per-package job budget は A/B で new 573.60s vs old 536.26s（約 7% 遅い）のため revert |
| [2026-12-22-autonomy-100x-1pct-load.md](2026-12-22-autonomy-100x-1pct-load.md) | 自動走行 精度100倍・負荷1/100 実装・計測レポート（2026-12-22） | 衝突判定 65,700→650 checks/s (101×)、LiDAR 44.4→24.5 µs/scan、R1 分割、3 コンテナ分離、基線 JSON `docs/perf/logs/baseline_e52b468_*.json` |
| [2026-12-14-orangepi5max-bottleneck-audit.md](2026-12-14-orangepi5max-bottleneck-audit.md) | Orange Pi 5 Max 実機ボトルネック徹底計測・最適化監査（2026-12-14） | `score_sum` 95.2% セル破棄バグ修正（小物体検出 4 倍）、`yolo_grasp_node` CPU 57.8%→26.4% (-54.3%)、WebUI AIスロップ 10→0。HW GL の Sim RTF 0.605→0.965 / RViz -74.1% は 2026-12-29 訂正で撤回（Panfrost HW GL は描画破損・LiDAR 崩壊のため aarch64 は software 既定、hardware は `MEISTER_GL=hardware` 明示時のみ・[pitfalls P13](../pitfalls.md)） |
| [orangepi5max-tuning.md](orangepi5max-tuning.md) | Orange Pi 5 Max (RK3588) 自律走行・アームビジョン調整ガイド | マッピング / ローカライゼーション / 低CPUフォールバック起動モードとチューニング指針 |
| [accuracy-cpu-25hz.md](accuracy-cpu-25hz.md) | 固定 25Hz・高精度検出・CPU <= 40%（2026-11-26） | `yolov8n-zoo.rknn` + `conf=0.45` で 24.7Hz・検出ノード CPU 32.3–32.6%・GT 7/7 検出 (0 FP) |
| [real-camera-30fps.md](real-camera-30fps.md) | 実カメラ入力での 30Hz 検出達成（2026-11-26 / RK3588） | USB カメラ実入力上限 25fps の裏付けと、30Hz 固定パブリッシュスケジューラの挙動記録 |
| [more-objects-detection.md](more-objects-detection.md) | より多くの物体検出（2026-11-26） | `yolov8s-zoo.rknn` への切替で混雑シーン 537 GT の Recall が 21.0% → 38.0% に改善（25Hz / ~16% CPU） |
| [arm-cam-30fps-slam.md](arm-cam-30fps-slam.md) | アームカメラ 30fps 検出 + ヘッドレス SLAM 並列ベンチマーク | `arm_vision_slam.launch.py` で RTF >= 0.8 を維持しつつ 30fps 級 NPU 推論を実測 |
| [arm-cam-live-detections.md](arm-cam-live-detections.md) | 非空検出（クラス名付き）>= 28Hz + ヘッドレス SLAM | テストターゲット (`vision_target:=true`) を用いた非空 `/detections` 継続パブリッシュの実測記録 |
| [stable-drive-accurate-vision.md](stable-drive-accurate-vision.md) | 自律走行安定化 + 30fps 高精度検出の同時達成（Round 3） | 6/6 ゴール到達・走行中 33.6Hz（0 ギャップ / 258.6s）・RTF 中央値 0.897–0.950 を実測 |

## 関連スクリプト

- `measure_static_accuracy.py` — 静止画（`bus.jpg`, `person_dog_horse.jpg`）での `conf` 閾値スイープ評価
- `evaluate_coco_subset.py` — COCO val2017 混雑サブセット（11枚 / 537 GT）評価
- `measure_rtf.py` — Gazebo RTF 計測
- `capture_arm_image.py` / `capture_detections.py` / `capture_detections_live.py` — カメラ・検出結果キャプチャ
- `drive_in_view.py` / `record_stable_drive.py` / `summarize_bag.py` / `summarize_stable_drive.py` — 走行安定性計測・集計
