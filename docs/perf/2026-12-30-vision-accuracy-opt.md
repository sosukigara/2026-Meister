# 実機画像認識パイプライン 根本最適化 A/B 実測レポート (2026-12-30)

> 対象ホスト: Orange Pi 5 Max (RK3588, 8 cores: A55×4 + A76×4, 7.7 GiB RAM, `librknnrt.so` 有効)
> ベースライン: `36efc627` (`origin/main`)
> 作業ブランチ: `feat/vision-accuracy-opt`（worktree `.worktrees/vision-accuracy-opt`）
> 接続実機: LD-D500 LiDAR (`/dev/ttyUSB0`) + EMEET SmartCam C960 (`/dev/video0`)
> 未接続実機: ESP32 main_board / FOC 3 基板（`comm_check`・実走行・実機アーム把持は **★要確認★** / **✗ Unverified**）
> 判定語彙は [AGENTS.md](../../AGENTS.md) §7 (R10) に準拠。

## 1. ベースライン (`36efc627`) の課題

1. **モデル制約**: `yolo11s-640x384-zoo.rknn`（INT8 フル量子化）を使っており、配置済み `yolo11m-hybrid-zoo.rknn`（FP16 出力ヘッドのハイブリッド量子化）と比べて小物体・中信頼度物体の取りこぼしがあった。
2. **異クラス重複とクラス振動**: `RknnYolo::Nms` も `MultiObjectTracker` も同一クラス内のみを見ていたため、ライブ 15 秒計測で **異クラス重複 144 ペア・クラス切替 58 回** が発生。
3. **静止ジッタとゴースト**: `MultiObjectTracker` が固定ゲイン (`alpha=0.65`) のため静止物体でも中心 **1.680 px**・サイズ **2.974 px**（動き時 6.713 / 9.097 px）の揺れが発生していた。
4. **把持姿勢未出力 & 低照度未対応**: `compute_grasp_in_node=False` で把持角度 (`theta`) が 0 のまま、Core 2 の `FastSAM_S.rknn` も通常運用で未使用。また暗所・低コントラスト時の適応補正が未実装だった。

## 2. モデル・解像度・NPU 3コア配分ベンチマーク（Measured）

C++ 本番コード直結ハーネス（`rknn_yolo.cpp` / `rknn_fastsam.cpp` / `RknnYoloPool`）で実カメラ録画クリップ（`yuyv_640x360`, `mjpg_1280x720`, 同一シーン縮小 `same_640x360`）を評価。

| モデル | 入力クリップ | w | dual | 単体 ms | 実効 fps | det/f | high/f | small/f | avg score | long trk | FastSAM ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `yolo11s-640x384-zoo.rknn` | `yuyv_640x360` | 2 | 0 | 18.7 | 101.3 | 2.97 | 2.45 | 0.37 | 0.743 | 4 | — |
| `yolo11m-zoo.rknn` | `yuyv_640x360` | 2 | 0 | 71.6 | 26.6 | 4.55 | 3.83 | 0.57 | 0.751 | 5 | — |
| **`yolo11m-hybrid-zoo.rknn`** | **`yuyv_640x360`** | **2** | **0** | **83.4** | **22.6** | **4.57** | **3.98** | **0.57** | **0.762** | **5** | — |
| `yolo11m-hybrid-zoo.rknn` | `yuyv_640x360` | 3 | 0 | 83.3 | 32.6 | 4.57 | 3.98 | 0.57 | 0.762 | 5 | — |
| `yolo11l-832x480-zoo.rknn` | `yuyv_640x360` | 2 | 0 | 91.2 | 20.8 | 4.42 | 3.12 | 0.52 | 0.699 | 5 | — |
| `yolo11l-832x480-hybrid-zoo.rknn` | `yuyv_640x360` | 2 | 0 | 102.7 | 18.3 | 4.55 | 3.53 | 0.50 | 0.708 | 5 | — |
| `yolo11l-zoo.rknn` | `yuyv_640x360` | 2 | 0 | 91.1 | 20.9 | 4.05 | 2.75 | 0.50 | 0.702 | — | — |
| `yolo11s-640x384-zoo.rknn` | `same_640x360` | 2 | 0 | 18.5 | 102.0 | 4.00 | 3.42 | 0.98 | 0.723 | 4 | — |
| `yolo11s-640x384-zoo.rknn` | `mjpg_1280x720` | 2 | 0 | 19.0 | 99.3 | 4.00 | 3.42 | 0.98 | 0.723 | 4 | — |
| **`yolo11m-hybrid-zoo.rknn`** | **`same_640x360`** | **2** | **0** | **82.8** | **22.8** | **5.75** | **4.72** | **1.02** | **0.722** | **6** | — |
| `yolo11m-hybrid-zoo.rknn` | `mjpg_1280x720` | 2 | 0 | 83.3 | 22.6 | 5.75 | 4.72 | 1.02 | 0.722 | 6 | — |
| `yolo11l-832x480-hybrid-zoo.rknn` | `same_640x360` | 2 | 0 | 103.0 | 18.3 | 3.42 | 3.15 | 1.08 | 0.795 | 3 | — |
| `yolo11l-832x480-hybrid-zoo.rknn` | `mjpg_1280x720` | 2 | 0 | 102.9 | 18.2 | 3.87 | 3.35 | 1.08 | 0.771 | 4 | — |
| `yolo11m-hybrid-zoo.rknn` | `mjpg_1280x720` | 2 | 1 | 83.6 | 11.2 | 5.95 | 4.62 | 0.97 | 0.725 | 5 | — |
| `yolo11m-hybrid-zoo.rknn` | `mjpg_1280x720` | 3 | 1 | 83.1 | 10.6 | 7.00 | 5.40 | 1.00 | 0.726 | 6 | — |
| **`yolo11m-hybrid-zoo.rknn` + `FastSAM_S`** | `mjpg_1280x720` | **2** | **0** | **83.2** | **22.7** | 5.63 | 4.50 | 0.97 | 0.726 | 5 | **49.8** |

**カメラ取得ベンチ（EMEET C960, 150 フレーム）**:
- `YUYV 640x360`: 29.50 fps / decode **0.83 ms** / CPU 27.1% / 無圧縮（JPEG アーティファクトゼロ）
- `MJPG 1280x720`: 29.49 fps / decode **6.82 ms** / CPU 20.3%

**採用決定**:
1. **モデル**: `yolo11m-hybrid-zoo.rknn`（`yolo11s-640x384` 比で検出数 +44〜54%、高信頼検出 +38〜62%、`yolo11l-832x480-hybrid` 比でも室内小〜中物体の取りこぼしが大幅に少ない）
2. **NPU 3コア配分**: **案 B（Core 0–1 YOLO 2並列 + Core 2 非同期 `FastSAM_S.rknn`）**。FastSAM 併走でも YOLO スループット 22.7 fps で低下なし。
3. **解像度**: **`640x360` YUYV**。同一シーン比較で `yolo11m-hybrid` の全指標が `1280x720` と小数点 3 桁まで一致し、デコードが 8.2 倍高速・無圧縮で把持輪郭にも有利。

## 3. 実施した根本改善

- **`include/umeonigiri_vision/cross_class_nms.hpp`**（新規）: 異クラス重複抑制 (`SuppressCrossClassDuplicates`, `iou_thres=0.72`) を `rknn_yolo.cpp` と `dual_scale_fusion.hpp` に接続。包含される小物体は IoU が低いため保持。
- **`include/umeonigiri_vision/multi_object_tracker.hpp`**:
  - Stage-3 異クラス高 IoU 紐づけ (`cross_class_match_iou=0.65`)
  - 固定長 4 スロットの減衰クラス投票ヒステリシス (`class_vote_decay=0.75`, `class_switch_margin=0.15`)
  - 速度適応型 EMA 平滑化 (`min_alpha=0.20`, `jitter_deadzone_px=6.0`)
  - 欠損フレームごとのスコア減衰 (`missed_score_decay=0.85`) と出力ゲート (`max_emit_missed=2`)
- **`include/umeonigiri_vision/image_enhancer.hpp`**（新規）: 間引きサンプリング（<0.1 ms）で明所を完全バイパスし、暗所・低コントラスト時のみ適応ガンマ LUT + Y チャネル CLAHE を適用。
- **`include/umeonigiri_vision/grasp_estimator.hpp`**（新規）: `yolo_grasp_node.cpp` から把持推定を切り出し（R1）、Stage-0 Lab 背景境界色差分離（影耐性）＋ Otsu/Canny フォールバック＋ 180° 周期角度平滑化 (`GraspPoseSmoother`) を実装。
- **`src/yolo_grasp_node.cpp`**: 上記モジュール統合、Core 2 非同期 `FastSAM_S.rknn` トップターゲット精密化スレッド（`fastsam_refine_target=true`, `0.25s` = 4 Hz、YOLO 推論非ブロック）、V4L2 `camera_sharpness`/`camera_contrast` および `auto_low_light_enhance` 動的パラメータ追加。
- **`real_robot.launch.py` / `pc_vision.launch.py`**: 既定モデル優先順位を `yolo11m-hybrid-zoo.rknn` 先頭へ更新。`real_robot.launch.py` は `conf=0.35`, `output_fps=15.0`, `display_fps=15.0`, `tracker_max_emit_missed=2`, `compute_grasp_in_node=True`, `fastsam_refine_target=True` を採用。

## 4. Before / After 実測比較（Measured）

### 4.1 オフライン同一クリップ A/B（120 フレーム）

| クリップ | 指標 | Before (`yolo11s-640x384` 旧設定) | After (`yolo11m-hybrid` 全改善) | 変化 |
|---|---|---:|---:|---|
| 通常 `yuyv_640x360` | 高信頼検出/frame | 2.28 | **4.01** | **+75.9%** |
| 通常 `yuyv_640x360` | 小物体検出/frame | 0.73 | **0.83** | **+13.7%** |
| 通常 `yuyv_640x360` | 異クラス重複ペア | 8 | **1** | **-87.5%** |
| 通常 `yuyv_640x360` | クラス切替回数 | 5 | **0** | **-100%** |
| 通常 `yuyv_640x360` | 中心 / サイズジッタ | 4.523 / 8.737 px | **3.062 / 5.077 px** | **-32.3% / -41.9%** |
| 暗所 `dark_640x360` (0.35×) | 低照度補正発動フレーム | 0 | **120 / 120** | 自動発動 |
| 暗所 `dark_640x360` (0.35×) | 高信頼検出/frame | 2.76 | **3.92** | **+42.0%** |
| 暗所 `dark_640x360` (0.35×) | 把持抽出成功数 | 95 / 120 | **119 / 120** | **100% (有効フレーム)** |
| 暗所 `dark_640x360` (0.35×) | 中心 / サイズジッタ | 4.326 / 7.481 px | **3.143 / 5.710 px** | **-27.3% / -23.7%** |
| 動き `mjpg_1280x720` | 検出 / 高信頼 / frame | 6.38 / 4.21 | **7.28 / 4.93** | **+14.1% / +17.1%** |
| 動き `mjpg_1280x720` | 異クラス重複ペア | 2 | **0** | **-100%** |
| 動き `mjpg_1280x720` | 把持角度標準偏差 / フリップ | 48.24° / 17 | **36.36° / 11** | **-24.6% / -35.3%** |

※ 注: 通常 `yuyv_640x360` のオフライン A/B では Before と After でトップ対象 (`tracked[0]`) が異なる時間帯があり、After の単体 Lab 輪郭角度標準偏差は 38.80°（Before 18.25°）となった。ライブ実機では Core 2 非同期 `FastSAM_S.rknn` マスクが優先適用される。

### 4.2 ライブフルシステム `./launch` 実測（MJPEG 視聴 ON）

| 指標 | Baseline (`36efc627`) | After (`feat/vision-accuracy-opt`) | 変化 |
|---|---:|---:|---|
| `/detections` FPS (静止 / 動き) | 14.75 / 12.59 Hz | **14.73 / 13.78 Hz** | 目標 10〜15 Hz 維持 |
| `/detections` 遅延 p50 / max (動き) | 105.82 / 401.80 ms | **127.14 / 137.84 ms** | max スパイク **2.9× 短縮** |
| `/detections` 遅延 p50 / max (静止) | 103.80 / 109.91 ms | **126.61 / 132.36 ms** | +22.8 ms（Mモデル化） |
| 異クラス重複ペア (動き / 静止) | 144 / 0 | **3 / 0** | **-97.9%** |
| クラス切替回数 (動き / 静止) | 58 / 0 | **1 / 0** | **-98.3%** |
| 静止 中心 / サイズジッタ | 1.680 / 2.974 px | **0.795 / 1.251 px** | **-52.7% / -57.9%** |
| 把持角度出力率 (`theta != 0`) | 0.0% | **66.4%** (動き 61.0%) | 新規リアルタイム出力 |
| `/detection_image` FPS / 遅延 p50 | 14.75 Hz / 37.00 ms | **14.85 Hz / 36.18 ms** | 維持 |
| `vision_grasp_container` CPU / RSS | 6.0% / 178.1 MiB | **13.9% / 283.7 MiB** | +7.9% / +105.6 MiB |
| システム全体 CPU | 13.7% | **18.2%** (動き 16.9%) | +4.5% (余裕あり) |

Web UI `http://localhost:8088/api/vision`: `fps: 14.7`, `detection_age_ms: 13`, `frame_age_ms: 37`, `stale: false`、`person 0.912`, `keyboard 0.826`, `remote 0.250`。

## 5. テスト・品質ゲート結果（Measured）

- `BUILD_TESTING=ON ./build`: **PASS**（8 パッケージ、コンパイル警告 0 / エラー 0）
- `colcon test --packages-select umeonigiri_vision umeonigiri_autonomy umeonigiri_webnav`: **463 tests, 0 errors, 0 failures, 0 skipped**
  - 新規単体テスト: `test_cross_class_nms`, `test_image_enhancer`, `test_grasp_estimator`, `test_multi_object_tracker` 追加 4 件含む
- `./tools/ci_quality_gate.sh --fast`: **PASS**（config 一致、文字化け 0、巨大ファイル警告 0）

## 7. 追加対応: COCO クラス外全物体検出 (`FastSAM-x_640x352` 4 Hz 非同期ハイブリッド)

ユーザーから「全部を検出できていない」「あらゆるものを掴みたい」とのフィードバックを受け、Web UI スナップショットを確認したところ、机上の鍵・ESP32 基板・白箱・小型部品・パーツ袋などが COCO 80 クラス外のため YOLO11m 単体では検出不可だった。

### 7.1 実施内容
- **`src/rknn_fastsam_boxes.cpp`**: DFL softmax に `vmax` 減算を追加し、`exp()` オーバーフローによる検出抜けを防止。
- **`src/yolo_grasp_node.cpp`**:
  - `FastSamLoop` に購読者チェック（アイドル時推論停止）と専用 `MultiObjectTracker`（`min_hits=2`, `max_missed=3`, `max_emit_missed=1`, 適応平滑化）を導入し、単発ノイズ・チラつき・ブレを排除。
  - `AppendFastSamBoxes` の重複除外を `iou > 0.35 || inter / area_b > 0.80`（YOLO 枠内の液晶・シール等のサブパーツのみ除外し、隣接物体は保持）へ改善し、末尾をスコア降順ソートして高信頼な未知物体も `/target` 最優先候補になるよう変更。
  - `ComputeGrasp` の対象上限を `3 → 12` へ拡大し、全検出物体に把持中心・回転矩形・`bbox.center.theta` を付与。未知物体（`class_id < 0`）をシアン枠で視覚区別。
- **`launch/real_robot.launch.py`**: 16:9 ネイティブの `FastSAM-x_640x352.rknn` を優先し、`fastsam_all_enabled=True`, `fastsam_all_interval_s=0.25` (4 Hz), `fastsam_all_conf=0.26`, `fastsam_min_area_ratio=0.0010`, `fastsam_max_area_ratio=0.25`, `fastsam_refine_target=False` を設定。

### 7.2 ライブ実測結果（MJPEG 視聴 ON、12s、Measured）

| 指標 | YOLO11m 単体（第1段階） | YOLO11m + FastSAM-x 4Hz（最終） | 変化 |
|---|---:|---:|---|
| `/detections` FPS / `/detection_image` FPS | 14.73 / 14.85 Hz | **14.82 / 14.73 Hz** | 維持（Web UI 14.9 fps） |
| `/detections` 遅延 p50 / p95 / max | 126.61 / 130.11 / 132.36 ms | **131.79 / 138.41 / 151.88 ms** | スパイクなし |
| 検出数 / frame (min / avg / max) | 2 / 2.97 / 3 | **10 / 11.42 / 12** | **3.8× 全物体網羅** |
| 異クラス重複 / クラス切替 | 0 / 0（静止） | **0 / 0** | 完全ゼロ |
| 静止 中心 / サイズジッタ (14 トラック) | 0.795 / 1.251 px | **0.381 / 0.512 px** | **-52.1% / -59.1%** |
| 把持角度出力率 (`theta != 0`) | 66.4%（top-3） | **53.1%（全 12 物体対象）** | 未知物体も把持枠付与 |
| `vision_grasp_container` CPU / RSS | 13.9% / 283.7 MiB | **9.9% / 344.6 MiB** | 低 CPU 維持（+61 MiB） |
| システム全体 CPU | 18.2% | **18.2%** | 変化なし |

- **目視確認（Web UI `/api/vision.jpg`）**: 鍵 (`0.85`)・ESP32 基板 (`0.80`)・透明パーツケース (`0.60`)・リモコン (`0.79`)・電源アダプタ箱 (`0.33`)・キーボード (`0.80`)・右端白箱 (`TARGET`)・右下小物棒 (`0.67`)・左上小型電子部品 (`0.71`) のすべてに枠と黄色回転把持枠を確認。なお、机の強い照明反射光 (`0.78`) が 1 件 `object` として検出されており、環境照明による鏡面反射誤検出は **★要確認★**。
- **検証**: `BUILD_TESTING=ON ./build` 警告 0、`taskset -c 4-7 colcon test --packages-select umeonigiri_vision umeonigiri_autonomy` **463/463 PASS**、`./tools/ci_quality_gate.sh --fast` **PASS**。
- **安全ゲート**: `auto_grasp_real.yaml` は `target_classes: ["*"]` かつ `geometry_verified: false` のまま（実機アーム動作は未検証）。

## 8. 追加対応: eye-in-hand アーム先カメラ精度・カメラ枠/反射除外・モーメント重心

ユーザーから「カメラ枠全体が検出されることがある」「アーム先のカメラとして十分な精度がほしい」とのフィードバックを受け、eye-in-hand (`auto_grasp_real.yaml`: 直上 13 cm 接近・IBVS `±2.5 px`・`theta` 把持角制御) 前提で以下を実装・検証。

### 8.1 実施内容
- **`include/umeonigiri_vision/box_background_filter.hpp`**（新規）:
  - 4 辺すべてに接する枠を無条件でカメラ枠全体として除外、3 辺張り付き大面積枠・幅/高さが画面 85% 超の縁枠・COCO 背景面 (`bed=59`, `dining table=60`, 面積比 >= 35%) を除外。
  - `IsSpecularHighlightBox` で均一な白飛び照明反射スポット（中央 60% の平均輝度 >= 225・彩度 <= 18・輝度標準偏差 <= 20）を除外し、白いリモコン/箱等のテクスチャ付き実物体は保持。
- **`include/umeonigiri_vision/grasp_estimator.hpp` / `grasp_pose_smoother.hpp`**（R1 に従い分離）:
  - `ExtractBestGraspFromMask` で `cv::RotatedRect(center, size, angle_deg)` を再構成し、縦長物体の把持枠 90° 横ズレを解消。
  - 輪郭モーメント重心（`0.7 * moment + 0.3 * rect.center`、外接矩形内確認）を採用し、L 字・非対称物体でも実体中心を狙うよう改善。
  - `GraspPoseSmoother` のクラス切替・サイズ急変 (1.6×) 即時リセット、および固定 16 スロットの `MultiGraspPoseSmoother` による全物体独立 180° 周期角度平滑化を実装。
- **`src/yolo_grasp_node.cpp`**: 背景/反射除外フィルタと `MultiGraspPoseSmoother` を統合し、`PublishDetections` で実体把持重心を `bbox.center.position.(x, y)` へ反映（IBVS が背景込みの BBox 中心ではなく実体重心を狙う）。
- **`launch/real_robot.launch.py`**: `class_agnostic_grasp_fallback=False`（検出 0 件時の画面中央 50%×50% 巨大枠生成を停止）、`fastsam_max_area_ratio=0.48`（直上 13 cm 接近で対象が大きく映っても消えない上限）。

### 8.2 ライブ実測・目視確認（MJPEG 視聴 ON、10s、Measured）
- `/detections` FPS: **14.49 Hz**（Web UI **14.7 fps**、`/detection_image` 13.49 Hz）
- `/detections` 遅延: p50 **131.06 ms** / p95 287.13 ms / max 751.91 ms（起動直後のカメラ移動・初回処理スパイク含む）
- 検出数/frame: min 12 / avg **13.37** / max 14、異クラス重複: **0**、サイズジッタ: **1.238 px**（21 トラック）、中心ジッタ: 4.008 px（カメラ移動含む）、クラス切替: 16（同期間）
- 把持角度出力率 (`theta != 0`): **66.2%**
- `vision_grasp_container` CPU / RSS: **9.5% / 344.3 MiB**、システム全体 CPU: **14.4%**
- **目視確認（Web UI `/api/vision.jpg`）**: カメラ枠全体・机の白い照明反射スポットは消滅。オレンジパーツ袋 (`TARGET 0.93`, `13.4 deg`)・鍵 (`0.91`)・電源アダプタ箱 (`0.28`)・ミニキーボード (`0.60`)・リモコン (`0.87`)・右端白箱 (`0.88`)・右下小物棒 (`0.71`)・ESP32 基板 (`0.83`) の中心と角度が実体に一致。
- **検証**: `BUILD_TESTING=ON ./build` + 明示ターゲットビルド 警告 0、`taskset -c 4-7 colcon test --packages-select umeonigiri_vision umeonigiri_autonomy` **471/471 PASS (skipped 0)**、`./tools/ci_quality_gate.sh --fast` **PASS**。

## 9. 最終仕上げ: 周辺見切れ構造物・入れ子重複除外 & `ComputeGrasp` 軽量化

§8 評価で残っていた弱点（下端モニター縁・左端網棚・ESP32 基板二重枠・750 ms 遅延スパイク・把持中心ブレ）を解消して `main` へ統合。

### 9.1 実施内容
- **`include/umeonigiri_vision/box_background_filter.hpp`**:
  - `edge_touch_max_side_ratio=0.65`（画面端に接し幅/高さが 65% 超の周辺構造物を除外）と `corner_touch_max_area=0.04`（未知枠が角 2 辺に張り付き面積比 >= 4% を除外）を追加。
  - `SuppressNestedDuplicates(iou=0.45, contain=0.80)` を追加し、`FastSamLoop` 内で入れ子重複提案を統合。
- **`include/umeonigiri_vision/grasp_pose_smoother.hpp`**: 中心移動 `dist <= 6.0 px` で実効ゲインを `min_alpha=0.12`（角度 `0.15`）へ絞る適応デッドゾーン平滑化を追加。
- **`include/umeonigiri_vision/grasp_estimator.hpp`**: `kMaxGraspRoiDim` を `160 → 96` へ軽量化し、Lab 距離計算のピクセルごと `sqrt()` を重み付きマンハッタン距離（`0.6*|dl| + |da| + |db|`）へ変更。
- **`src/yolo_grasp_node.cpp`**: `kMaxGraspCandidates` を `12 → 8` へ調整し、`PublishDetections` の把持重心反映を BBox 中心から `±25%` 以内にクランプ。

### 9.2 最終ライブ実測・目視検証（15s、MJPEG ON、Measured）
- `/detections` FPS: **14.76 Hz**（Web UI **14.8 fps**、`/detection_image` 14.69 Hz）
- `/detections` 遅延: p50 **130.21 ms** / p95 **135.65 ms** / max **295.18 ms**（旧 750.48 ms から **2.5× 短縮**）
- 異クラス重複: **0**、検出数/frame: 15〜17（平均 15.59）、`vision_grasp_container` CPU: **14.4%**（定常 9.3%）、RSS: **344.2 MiB**、システム全体 CPU: **20.0%**
- **目視確認（Web UI `/api/vision.jpg`）**: 下端モニター縁・左端網棚・机上の白い照明反射スポット・カメラ枠全体は完全消滅。鍵 (`TARGET 0.93`, `0.0 deg`, `(193, 242)`)・オレンジ袋 (`0.93`)・リモコン (`0.70`)・キーボード (`0.78`)・透明ケース (`0.20`)・電源箱 (`0.33`)・ESP32 基板 (`0.91`)・右端白箱 (`0.82`)・右下小物棒 (`0.62`) を検出確認。
- **検証**: ビルド警告 0、`taskset -c 4-7 colcon test --packages-select umeonigiri_vision umeonigiri_autonomy umeonigiri_webnav` **473/473 PASS (skipped 0)**、`./tools/ci_quality_gate.sh --fast` **PASS**。
- **残存する軽微事項（★要確認★）**: 左下隅の見切れ隙間（面積 2.8% < `corner_touch_max_area=0.04`）が 1 件残存、また ESP32 基板の縦長ピンヘッダ部と本体が隣接枠として残るケースあり。計測中に画面右上へ腕（`person 0.86`）が映り込んだため一時的に `center_jitter=2.78 px` / `class_switches=31` が計上された。実機アーム把持は未接続のため **✗ Unverified**。

## 6. R10 ステータス・既知事項

- **Measured**: 上記ベンチマーク・オフライン A/B・ライブ実測・テスト/品質ゲートすべて。
- **Confirmed from primary source**: `FillDetection2D` の `id`/`class_id` 契約、EMEET C960 の `YUYV 640x360` / `MJPG 1280x720` 実動作、`.meister_launch_plan_real_npu_4_*.manifest.3` が `yolo11m-hybrid-zoo.rknn` と `FastSAM_S.rknn` を読み込み済みであること。
- **Needs confirmation (`★要確認★`)**:
  - ESP32 main_board 未接続のため、`umeonigiri_comm_check`・`umeonigiri_hz_measure`・実走行時の認識精度未確認。
  - `FastSAM_S` 非同期精密化および `GraspPoseSmoother` による実物体把持点の長期角度安定性。
  - `yolo11m-hybrid-zoo.rknn` の実環境におけるさらなるクラス誤分類確認（COCO 80 クラス外の独自物体は未対応）。
- **✗ Unverified**: 実機アームハードウェア統合・実物体把持（[AGENTS.md](../../AGENTS.md) 通り未検証）。
- **範囲外の既知事項**: ベースライン起動時ログに `slam_toolbox: Message Filter dropping message` が約 3〜4 秒ごとに発生（本タスクの画像認識最適化範囲外）。
