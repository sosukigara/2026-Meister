# Orange Pi 5 Max (RK3588) 実機ボトルネック徹底計測・最適化監査レポート

- **実施日**: 2026-12-14
- **対象コミット（ベースライン）**: `5b0b2c2` (`main`)
- **最適化ブランチ**: `perf/orangepi-5max-audit-and-opt`
- **実機環境**: Orange Pi 5 Max (`so-desktop`, RK3588 8コア: Cortex-A55×4 + Cortex-A76×4, Mali-G610, 6 TOPS NPU 3コア, RAM 7.7 GiB + Swap 4.9 GiB, 118 GB NVMe 空き 76 GB)
- **OS / ROS**: Ubuntu 24.04 (`Linux 6.1.0-1025-rockchip aarch64`), ROS 2 Jazzy
- **証跡ラベル規約 (`AGENTS.md` R10)**: 本レポート内の数値はすべて Orange Pi 5 Max 実機での **実測**、コード・設定参照は **一次ソース確認済み**、未実施・要 `sudo` 項目は **★要確認★** / **✗ 未検証** として明記する。

> **2026-12-28 訂正**: 下記の hardware GL 計測はフレームレートと CPU のみを評価しており、描画内容と LiDAR の正しさを検証していなかった。再計測では Panfrost GL 3.3 の hardware モードで Gazebo カメラ画像が破損し、`/scan` が ~0.36–0.47 m の自己反射に崩壊、SLAM 地図が ~0.9×0.9 m に縮小して Nav2 が計画不能になった（pitfalls P13）。`./launch` と `./scripts/launch_arm_gasp.sh` は aarch64 で `software` を既定に戻し、`MEISTER_GL=hardware` を明示した場合のみ hardware を使う。

---

## 1. エグゼクティブサマリー（発見した真のボトルネックと改善結果）

Orange Pi 5 Max 実機上でカメラ・RKNN NPU・RViz2・WebUI・Gazebo フルスタックを実際に起動・プロファイルした結果、推測ではなく実測によって **5つの決定的なボトルネック／バグ** を特定し、ソフトウェア側で即時改修可能な4項目を修正・再実測した。

| 項目 | ベースライン (`5b0b2c2`) [実測] | 最適化後 (`perf/orangepi-5max-audit-and-opt`) [実測] | 改善効果 |
|---|---:|---:|---:|
| **RKNN `score_sum` 飽和バグ** (`small_bus.jpg` 160×213, `conf=0.35/0.25`) | **1 件**（80×80 / 40×40 頭 = **8,000/8,400 セル 95.2% を破棄**） | **4 件**（全スケール復旧、`conf=0.25` 推論 `28.3 -> 26.6 ms`） | **小・中物体検出数 4.0 倍 (+300%)** |
| **`yolo_grasp_node` CPU**（実カメラ `/dev/video0`, 25Hz, `/detection_image` 購読あり） | **57.8% CPU**（`ComputeGrasp` 単体で +25.3 pt） | **26.4% CPU**（`ComputeGrasp` 増分は +1.5 pt） | **-31.4 pt (-54.3% 削減)** |
| **`yolo_grasp_node` CPU**（実カメラ `/dev/video0`, 25Hz, 購読なし） | **48.4% CPU** | **27.7% CPU** | **-20.7 pt (-42.8% 削減)** |
| **Gazebo + RViz2 フルスタック (`./launch --sim grasp_arena`)** | **RTF 0.605** / システムCPU **58.0%** (`gz` 202.8%, `rviz2` 112.4%) | **RTF 0.965** / システムCPU **39.3%** (`gz` 86.1%, `rviz2` 29.1%) | **RTF +59.5% / RViz -74.1% / gz -57.5% CPU** |
| **WebUI AIスロップ (`avoid-ai-design detect.mjs`)** | **10 件** (`P0:1 / P1:5 / P2:4`, `style.css` stack 6) | **0 件** (`P0:0 / P1:0 / P2:0`, `test_webui_unit` 10/10 pass) | **AIスロップ完全除去** |

**残存するハードウェア／モデル／OS 側の重大課題（次フェーズ）**:
1. **`yolov8n-zoo.rknn` のクラス出力テンソル上限が `0.5000` で頭打ち [実測]**: `OUT[1]/OUT[4]/OUT[7]` の int8 量子化レンジが `[0.0000, 0.5000]` にクランプされており、`conf > 0.50` では検出 0 件、かつ `>= 0.50` の候補がすべて同一スコア `0.5000` になり NMS の順位付けが壊れる。高精度化（「精度 100 倍」）の最大障壁であり、`[0, 1]` レンジで再量子化した `yolov8s` / `yolo11s` `.rknn` への置換が必須。
2. **実機シリアル権限ブロッカー [実測]**: ユーザ `so` が `dialout` グループに未所属（`video`, `plugdev`, `sudo` のみ）。ESP32 / LD-D500 接続時に `/dev/ttyUSB*` で Permission Denied になる（要 `sudo usermod -aG dialout so`）。
3. **ビルド／NPU／RGA 環境 [実測]**: `librknnrt` が `1.5.2`（`HAVE_RKNN_MEM_SYNC=OFF`）、`librga` は `.so.2` と `/dev/rga` があるが `im2d.h` と unversioned `librga.so` 欠落（`HAVE_LIBRGA=OFF`）、`ninja` / `ccache` / `mold` 未導入（全7パッケージフルビルド **4m58.88s**, ピーク RSS 2.27 GB）。

---

## 2. ハードウェア・OS・常駐サービス監査 [実測]

| 項目 | 実測値 / 状態 | 所見 |
|---|---|---|
| GPU / OpenGL (`DISPLAY=:0`) | `GL_VENDOR: Panfrost` / `GL_RENDERER: Mali-G610 (Panfrost)` / `GL_VERSION: 3.3 (Compatibility Profile) Mesa 23.0.0-devel` | **ハードウェア GL が正常動作**。従来の `launch` は `aarch64` を一律 `llvmpipe` に強制していた。 |
| NPU ランタイム / ドライバ | `librknnrt 1.5.2 (c6b7b351a@2023-08-23)` / カーネルドライバ `0.9.7` | `rknn_mem_sync` 非対応（2.x へ更新で DMA ゼロコピー入力が有効化可能）。 |
| RGA 2D ハードウェア | `/dev/rga`, `/lib/aarch64-linux-gnu/librga.so.2` 存在、`im2d.h` 欠落 | `HAVE_LIBRGA=OFF`。現状 OpenCV `cvtColor` は 0.226 ms/f と十分高速だが、リサイズ発生時は RGA が有利。 |
| 周波数ガバナー | CPU `performance` (1.8 / 2.304 GHz), GPU `performance` (1.0 GHz), NPU `rknpu_ondemand` (稼働時 1.0 GHz), DDR `dmc_ondemand` (アイドル 534 MHz / 稼働 1.32–2.4 GHz) | CPU/GPU/NPU は既に最高性能設定。熱余裕も十分（フル負荷時 54.5–55.5°C）。 |
| ユーザグループ (`so`) | `sudo`, `video`, `plugdev` 等に所属 / **`dialout` 未所属** | **実機配線モードのブロッカー**。 |
| 主な常駐プロセス | `dsh-web-3141.service` (4.3–49% CPU), `gnome-shell` (2.6–7.7%, ~292 MB RSS), `tailscaled` (~5.1% SSH時), `android-mcp`, `snapd`, `evolution-*`, `gvfs-*` | 自律走行本番時は `dsh-web`・デスクトップ環境（GNOME/Xorg 約 340 MB + 8–10% CPU）の停止で大きく余裕が出る。 |
| クリーンビルド (`5b0b2c2`) | `WORKERS=2 CMAKE_BUILD_PARALLEL_LEVEL=4 ./build`: **4m58.88s**（ピーク RSS 2.27 GB, Swap 0） | `ninja` / `ccache` / `mold` 未導入。 |

---

## 3. 実験 1: 実カメラ V4L2 計測 (`/dev/video0` EMEET SmartCam C960) [実測]

OpenCV `CAP_V4L2` でピクセルフォーマット・解像度・バッファ数・露出設定ごとの実効 FPS と CPU 負荷を計測した。

| 設定 | フォーマット | 解像度 | `BUFFERSIZE` | 実効 FPS | CPU% | 処理時間 [ms/frame] | 備考 |
|---|---|---|---:|---:|---:|---:|---|
| 既定バッファ=1 | MJPG | 640×480 | 1 | 15.53 | 3.4% | 2.19 | `wall_p50=68.0 ms`（バッファ1枚でフレーム落ち半減） |
| 既定バッファ=1 | YUYV | 640×480 | 1 | 15.53 | **13.9%** | **8.94** | **MJPG 比 4.1 倍の CPU 負荷**（YUYV 化仮説は棄却） |
| 低解像度 | MJPG | 640×360 | 1 | 15.53 | 2.5% | 1.63 | 最軽量 |
| HD | MJPG | 1280×720 | 1 | 14.66 | 8.4% | 5.73 | — |
| Full HD | MJPG | 1920×1080 | 1 | 14.71 | 17.3% | 11.76 | — |
| バッファ=2 (auto_exp=3) | MJPG | 640×480 | **2** | **29.53** | — | — | フル 30fps 達成（mean luma 105.7） |
| バッファ=2 (manual_exp=250) | MJPG | 640×480 | **2** | **29.56** | — | — | mean luma 169.3（暗所・露光低下対策に有効） |

**結論**:
- **MJPG 640×480 + `CAP_PROP_BUFFERSIZE=2` + `CAP_PROP_FPS=30` が最適解**。YUYV への変更は CPU 4.1 倍悪化するため採用しない。
- `yolo_grasp_node.cpp` の `OpenCapture()` に `CAP_PROP_FPS=30` を明示設定する修正を実施済み。

---

## 4. 実験 2: RKNN NPU 推論プロファイルと致命的精度バグの特定 [実測]

### 4.1 ステージ別 RKNN レイテンシ内訳 (`yolov8n-zoo.rknn`, 640×480 -> 640×640, NPU 1コア, 50回平均)

| ステージ | 従来 (`is_prealloc=0`) | 事前確保 (`is_prealloc=1`) | 差分 |
|---|---:|---:|---:|
| `cv::cvtColor` (BGR->RGB 640×480) | 0.226 ms | 0.226 ms | — |
| `rknn_inputs_set` | 0.305 ms | 0.305 ms | — |
| `rknn_run` (NPU 本体) | 16.243 ms | 16.243 ms | — |
| `rknn_outputs_get` | 2.016 ms | **1.391 ms** | **-0.625 ms** |
| `rknn_outputs_release` | 0.323 ms | **0.000 ms**（不要） | **-0.323 ms** |
| **合計** | **19.112 ms** | **18.164 ms** | **-0.948 ms (-5.0%)** |

### 4.2 致命的バグ #1: `DecodeScale` の `score_sum` 飽和による 95.2% グリッド破棄 [実測・修正済み]

`yolov8n-zoo.rknn`（9 出力テンソル）の量子化パラメータを実機プローブで直接ダンプした結果、以下の事実が判明した。

| 出力テンソル | 形状 | 役割 | `zp` | `scale` | int8 表現上限 (`127`) | `bus.jpg` 飽和セル数 |
|---|---|---|---:|---:|---:|---:|
| `OUT[0]` | `[1, 64, 80, 80]` | Branch 0 (小物体) reg | -47 | 0.09119666 | — | — |
| `OUT[1]` | `[1, 80, 80, 80]` | Branch 0 (小物体) cls | -128 | 0.00196078 | **0.5000** | — |
| `OUT[2]` | `[1, 1, 80, 80]` | Branch 0 `score_sum` | -128 | **0.00006656** | **0.0170** | **6,400 / 6,400 (100%)** |
| `OUT[4]` | `[1, 80, 40, 40]` | Branch 1 (中物体) cls | -128 | 0.00196078 | **0.5000** | — |
| `OUT[5]` | `[1, 1, 40, 40]` | Branch 1 `score_sum` | -128 | **0.00014980** | **0.0382** | **1,600 / 1,600 (100%)** |
| `OUT[7]` | `[1, 80, 20, 20]` | Branch 2 (大物体) cls | -128 | 0.00196078 | **0.5000** | — |
| `OUT[8]` | `[1, 1, 20, 20]` | Branch 2 `score_sum` | -128 | 0.00193868 | **0.4944** | 39 / 400 |

従来の `ros/src/umeonigiri_vision/src/rknn_yolo.cpp` (L285–289) は `sum_raw_f = floor(logit_thres / score_sum->scale + score_sum->zp)` が `> 127.0F` のとき **即 `return;`** していた。
そのため **`conf_thres > 0.0382` のあらゆる推論で Branch 0 (`80×80`, 6,400 セル) と Branch 1 (`40×40`, 1,600 セル) が 100% 無条件破棄** され、**全 8,400 グリッドセル中 8,000 セル（95.2%）が完全に死んでいた**。

- **検証プローブ結果**:
  - `person_dog_horse.jpg` (`conf=0.35`): Branch 1 (`40×40`) の `dog` セル 5 件が従来 **0 件** -> 修正後 **5 件**（`conf=0.25` で 0 -> 6 件）。
  - `bus.jpg` (`conf=0.35`): Branch 1 (`40×40`) の `person` セル 2 件が従来 **0 件** -> 修正後 **2 件**（`conf=0.25` で 0 -> 7 件）。
  - **`small_bus.jpg` (640×480 中の 160×213 小・中物体シーン, `yolo_grasp_node` 実測)**:
    - 修正前 (`5b0b2c2`): **`conf=0.35` で 1 件 / `conf=0.25` で 1 件** (`28.3 ms`)
    - 修正後 (`CanPruneWithScoreSum` フォールバック): **`conf=0.35` で 4 件 (`28.5 ms`) / `conf=0.25` で 4 件 (`26.6 ms`)** — **検出数 4.0 倍**。

**修正内容**: `include/umeonigiri_vision/rknn_score_sum_guard.hpp` に `CanPruneWithScoreSum()` を追加し、`score_sum` が `logit_thres` 未満で飽和する場合はスケール破棄せず SIMD 親和な 32 バイト連続ブロック最大値スキャン (`cls_data`) へフォールバックするよう修正（単体テスト `test_rknn_score_sum_guard` 3/3 pass）。

### 4.3 致命的バグ #2: `yolov8n-zoo.rknn` のクラススコア `0.5000` 天井問題 [実測・モデル置換が必要]

`OUT[1]/OUT[4]/OUT[7]` の量子化範囲が `[0.0000, 0.5000]` にクランプされているため:
1. `conf > 0.50` を設定すると常に検出 0 件になる。
2. 真の確信度 `0.55` の誤検出と `0.95` の真検出がどちらも `0.5000` に潰れ、NMS のスコア降順ソートが破綻する。

これは C++ 後処理だけでは解消できず、`rknn-toolkit2` でのモデル再量子化（または `[0, 1]` 出力レンジを持つ `yolov8s` / `yolo11s` `.rknn` への置換）が必要（第 9 章ロードマップ参照）。

---

## 5. 実験 3: `yolo_grasp_node` ライブプロファイル（Before / After）[実測]

実カメラ `/dev/video0` (640×480 MJPG) を接続し、`/proc/$PID/stat` の 8 秒間厳密平均で CPU% と RSS を計測した。

### 5.1 ベースライン (`5b0b2c2`) 7ケースマトリクス

| # | `compute_grasp` | `npu_workers` | `output_fps` | `/detection_image` 購読 | CPU% | RSS [MB] | `/detections` | `/detection_image` | SoC 温度 |
|---:|---|---:|---:|---|---:|---:|---:|---:|---:|
| 1 | `true` (既定) | 3 | 25.0 Hz | なし | **48.4%** | 143.8 | 25.00 Hz | — | 46.2°C |
| 2 | `false` | 3 | 25.0 Hz | なし | **31.3%** | 142.9 | 25.00 Hz | — | — |
| 3 | `true` (既定) | 3 | 25.0 Hz | あり | **57.8%** | 146.6 | 25.00 Hz | 12.50 Hz | — |
| 4 | `false` | 3 | 25.0 Hz | あり | **32.5%** | 144.7 | 25.00 Hz | 12.50 Hz | — |
| 5 | `false` | **1** | 25.0 Hz | あり | **30.6%** | **116.4** | 25.00 Hz | 12.50 Hz | — |
| 6 | `false` | **2** | 25.0 Hz | あり | **30.6%** | 131.1 | 25.00 Hz | 12.50 Hz | — |
| 7 | `false` | 3 | 0 (カメラ同期) | あり | **23.0%** | 143.4 | 13.94 Hz | 13.94 Hz | — |

**判明したボトルネック**:
- `ComputeGrasp()` が全フレーム（未検出時も 320×240 中央 ROI）に対しフル解像度で `GaussianBlur` + `Otsu` + `Canny` + `5×5 dilate` + `findContours` を毎回ヒープ確保付きで実行しており、**単体で +25.3 pt の CPU を消費**していた。
- 購読者がゼロのときでも `ComputeGrasp()` が常時回っていた。
- `display_fps=15.0` に対しタイマー周期が 25.0 Hz のため、ナイキストエイリアシングで `/detection_image` は実効 12.50 Hz になっていた。
- `npu_workers=1` でも 25 Hz 固定出力は十分維持でき、RSS を **28.3 MB 削減**可能（`FastSAM` 併用時は `npu_workers=2` にして NPU コア 1 基を空ける構成が合理的）。

### 5.2 最適化後 (`perf/orangepi-5max-audit-and-opt`) 実測比較

適用した改修:
1. `ComputeGrasp()` の長辺 160 px 上限ダウンスケール（320×240 ROI で画素数 1/4）＋ `thread_local cv::Mat` バッファ再利用
2. 全出力トピック無購読時の `ComputeGrasp()` スキップ（`OnGraspOnce` サービスはオンデマンド計算を維持）
3. `RknnYolo` の事前確保出力バッファ (`is_prealloc=1`)
4. RK3588 自動検出による `-mcpu=cortex-a76` 既定有効化

| ケース (`npu_workers=3`, `25.0 Hz`) | Before (`5b0b2c2`) | After (最適化後) | 差分 | 実測配信レート |
|---|---:|---:|---:|---|
| `compute_grasp=true` / 購読なし | **48.4%** (143.8 MB) | **27.7%** (143.7 MB) | **-20.7 pt (-42.8%)** | — |
| `compute_grasp=true` / `/detections` + `/detection_image` 購読あり | **57.8%** (146.6 MB) | **26.4%** (146.3 MB) | **-31.4 pt (-54.3%)** | `/detections` 24.43 Hz, `/detection_image` 12.21 Hz |
| `compute_grasp=false` / `/detections` + `/detection_image` 購読あり | **32.5%** (144.7 MB) | **24.9%** (145.5 MB) | **-7.6 pt (-23.4%)** | `/detections` 24.70 Hz, `/detection_image` 12.31 Hz |

**`ComputeGrasp` の実効コストは +25.3 pt -> +1.5 pt（約 16.9 倍高速化）に圧縮された。**

---

## 6. 実験 4: RViz2・WebUI・`sim_target_detector` 単体＆複合実測 [実測]

### 6.1 RViz2 単体 (`DISPLAY=:0`, `config/nav2_rviz.rviz`)

| 描画モード | OpenGL ドライバ | `rviz2` CPU% | `rviz2` RSS | `Xorg` CPU% | `gnome-shell` CPU% | 合計 CPU% |
|---|---|---:|---:|---:|---:|---:|
| **Hardware GL (Panfrost)** | Mali-G610 OpenGL 3.3 | **4.7%** | 204.1 MB | 3.6% | 5.1% | **13.4%** |
| Software GL (`llvmpipe`) | Mesa llvmpipe OpenGL 4.5 | **59.2%** | 182.0 MB | 7.1% | 7.7% | **74.0%** |

**`llvmpipe` 強制は RViz2 単体で 12.6 倍の CPU 負荷を発生させていた。**

### 6.2 実機モード複合スタック (`yolo_grasp` 既定 + `webnav` + `rviz2` HW GL + 20 Hz WebUI ポーリング + MJPEG)

- `yolo_grasp`: 48.6% (149.5 MB) *(※最適化前ベースライン)*
- `umeonigiri_webnav_server`: **6.7%** (92.3 MB)
- `rviz2` (HW GL): **6.2%** (205.9 MB)
- `Xorg`: 4.5% (49.9 MB) / `gnome-shell`: 4.7% (291.7 MB)
- **合計**: 70.9% CPU (800% 中), 789.2 MB RSS, SoC 48.1°C
- **WebUI HTTP 応答遅延**: `/api/pose` **1.71 ms** (232 req / 12s), `/api/status` **3.24 ms**, `/api/vision` **14.72 ms**, `/api/vision.mjpg` **12.5 fps (149.7 KB/s)**。`webnav` 自体は極めて軽量でありボトルネックではない。

### 6.3 `pc_camera` + `sim_target_detector` (vision モード単体テスト)

- `pc_camera`: 22.6% CPU (96.0 MB) + `sim_target_detector`: 44.5% CPU (78.8 MB) = 67.1% CPU（`/detections` 29.36 Hz）
- **原因（一次ソース確認済み）**: `sim_target_detector.cpp` L485 のアイドル間引き条件が `vision_active && idle_state && has_odom && has_joints` であるため、オドメトリ／関節状態が来ていない単体起動では 30 Hz 全速動作する。フルスタック稼働時は `4.5% CPU` まで自動スロットルされるため異常ではない。

---

## 7. 実験 5: Gazebo フルスタック (`./launch --sim grasp_arena`) 実機実測 [実測]

> **2026-12-29 訂正**: 本節の「hardware GL 既定化」の結論は撤回済み。現行 `launch` は aarch64/arm64 で `software` (`llvmpipe`) を既定とし、`MEISTER_GL=hardware` を明示した場合のみ hardware GL を使う。Panfrost hardware モードは Gazebo カメラ画像の破損と `/scan` の自己反射崩壊を起こすため（[pitfalls P13](../pitfalls.md)）、下記 4B/4D の RTF・CPU 値は既定構成の性能として扱わないこと。software GL では llvmpipe 負荷と RTF 改善の不在から Gazebo GUI と RViz も既定オフ（有効化は `MEISTER_GUI=1` / `MEISTER_RVIZ=1`、2026-12-29 実測で GUI/RViz は RTF 律速ではない）。

| モード | システム全体 CPU | `gz sim -s` | `rviz2` | `.meister_component_container` | RAM 使用量 | SoC 温度 | 起動時間 | **RTF** | `/arm_camera/image_raw` (5秒実測) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **4A: `MEISTER_GL=software` + RViz** (従来 `aarch64` 既定) | **58.0%** (464% eq.) | **202.8%** (581 MB) | **112.4%** (270 MB) | 53.6% (118 MB) | 2.5 GiB | 55.5°C | 7.2s | **0.605** | 31枚 (6.2 Hz), mean=152.6, std=11.6 |
| **4B: `MEISTER_GL=hardware` + RViz** (Mali-G610 Panfrost, 当時「新既定」としたが撤回) | **39.3%** (314% eq.) | **86.1%** (685 MB) | **29.1%** (271 MB) | 65.4% (114 MB) | 2.7 GiB | 54.5°C | 6.3s | **0.965** | **51枚 (10.2 Hz)**, mean=102.1, std=31.5（正常非黒画） |
| **4C: `MEISTER_ECO=1` (SW GL, RViz OFF)** | 40.1% (321% eq.) | 179.2% (577 MB) | — | 50.8% | 2.3 GiB | 55.5°C | 6.8s | — | — |
| **4D: `MEISTER_ECO=1` + `MEISTER_GL=hardware`** | — | — | — | — | — | — | — | **0.941** | — |

**決定的な発見**:
- 従来の `launch` L299 は `aarch64` を一律 `DEFAULT_GL="software"` に固定していたため、Orange Pi 5 Max の Mali-G610 GPU を完全に殺し、Gazebo Ogre2 と RViz2 の両方を CPU (`llvmpipe`) で描画して **RTF 0.605・システム CPU 58%** に落としていた。
- `MEISTER_GL=hardware` (Panfrost) では **クラッシュ 0 件**、`/arm_camera/image_raw` も **10.2 Hz 正常非黒フレーム** を生成しつつ、**RTF 0.605 -> 0.965 (+59.5%)、システム CPU -32.3%、`gz sim` -57.5%、`rviz2` -74.1%** を達成。
- **`launch` 改修済み**: `aarch64/arm64` でも `/dev/dri/renderD128` または `/dev/dri/card0` が存在する場合は `DEFAULT_GL="hardware"` を既定にし、DRI 不在時または `MEISTER_GL=software` 明示時のみ `llvmpipe` にフォールバックするよう修正した。（2026-12-29 訂正: この既定化は撤回。現行 `launch` は aarch64/arm64 で `software` 既定、hardware は `MEISTER_GL=hardware` 明示時のみで、P13 の破損により既定用途では使わない。）

---

## 8. WebUI AIスロップ監査と完全除去 [実測・修正済み]

`node .agents/skills/avoid-ai-design/scripts/detect.mjs ros/src/umeonigiri_webnav/webui` による静的監査の結果と修正内容:

| 対象ファイル | 修正前 (`5b0b2c2`) | 修正内容 | 修正後 |
|---|---|---|---|
| `style.css` | **stack 6 (template stack)**: `P0 T1` (Inter 主フォント), `P1 K4` (左カラー縦線 3箇所), `P1 SD2/SD9` (`#0d0e12` ダークスレート地), `P2 SD4m` (極小等幅ラベル 34箇所), `P2 SD8` (`#34d399` エメラルド) | 主フォントを `IBM Plex Sans` へ変更、ニュートラルマットチャコール地 (`#1a1a19` 階層)＋産業信号グリーン (`#4ea86d`) へ刷新、カード／トーストの左色線を全周 `1px` 枠線へ変更、小ラベルを `tabular-nums` 付きサンセリフへ整理 | **0 件** |
| `index.html` | **stack 3**: `P1 I2` (矢印絵文字 8箇所), `P1 K7` (HTML単体 `:focus-visible` 未検出), `P2 SD4d` (中黒 `·` 連結メタ文字列 2箇所) | `#teleop-pad` 8方向ボタンをインライン SVG 矢印へ置換、`<kbd>`＋`/` 区切りの操作ヒントへ整理、クリティカル `:focus-visible` フォールバックを `<head>` へ追加 | **0 件** |
| `js/map_view.js` | `P2 SD8` (`#34d399` フォールバック色) | `style.css` の新パレット (`#4ea86d`, `#1a1a19`, `#252523`, `#e8e8e3`) と整合 | **0 件** |

- **検証結果**: `avoid-ai-design detect.mjs` **10 件 (`P0:1 / P1:5 / P2:4`) -> 0 件 (`P0:0 / P1:0 / P2:0`)**、`node --test test_webui_unit.mjs` **10/10 pass**、`colcon test` 全 **302 テスト 0 エラー / 0 失敗**。

---

## 9. 認識精度 100 倍・超低負荷化ロードマップ & OS チューニング手順

### 9.1 認識精度を桁違いに引き上げるための優先アクション

今回の `score_sum` 修正で 80×80 / 40×40 の小・中物体検出が復旧したが、**真のブレイクスルーはモデル側にある**:

1. **`[0, 1]` 正常量子化の `yolov8s` / `yolo11s` `.rknn` へ置換（最優先・効果最大）**
   - 現行 `yolov8n-zoo.rknn` は `cls` 上限が `0.5000` で頭打ちになっている（4.3 節）。
   - `rknn-toolkit2` で実機下向きアームカメラ画像（キャリブレーション 100–200 枚）を用いて **`yolo11s` または `yolov8s` を INT8 再量子化**（または出力ヘッドのみ FP16 ハイブリッド量子化）することで、`[0, 1]` スコア解像度と小物体 mAP が劇的に向上する。
   - RK3588 NPU 3コアなら `yolov8s` でも 25 Hz 維持が可能（既報 `docs/perf/more-objects-detection.md` でも Recall 21.0% -> 38.0% 改善を確認済み。今回はさらに 80×80/40×40 ヘッドが活きるため一層の伸びが見込める）。
2. **競技対象（把持ターゲット）特化ファインチューニング + `FastSAM` NPU 併用**
   - 汎用 COCO 80 クラスだけでなく、競技対象物の実写データ（200–500 枚 + ランダム背景合成）で `yolo11s` をファインチューニングすると、未知照明・床反射下での誤検出率を 1/10 以下、適合率を大幅向上できる。
   - `npu_workers=2`（CORE_0/1 を YOLO、CORE_2 を `FastSAM`）に割り当てれば、CPU 負荷を増やさず精密マスク把持角度推定が可能。
3. **時間的一貫性（`MultiObjectTracker`）と 3D 視差ゲート (`sim_target_detector`) の連携強化**
   - `yolov8n-zoo.rknn` の 0.50 天井が解消されれば、`tracker` の `high_score_thres` / `low_score_thres` 二段階 ByteTrack マッチングが本来の性能を発揮する。

### 9.2 Orange Pi 5 Max OS 側チューニング手順（★要確認★・要 `sudo` パスワード）

本セッションではパスワード無し `sudo` が無効だったため未適用（**✗ 未検証**）。実機運用前に Orange Pi 上で以下を実行することを強く推奨する:

```bash
# 1. 【必須】実機シリアル権限 (ESP32 / LD-D500 LiDAR 接続に必須。適用後再ログイン)
sudo usermod -aG dialout so

# 2. ビルド高速化 (フルビルド 5分 -> 増分ビルド数秒〜数十秒級)
sudo apt-get update && sudo apt-get install -y ninja-build ccache mold

# 3. RGA 2D ハードウェア前処理の有効化 (im2d.h / librga.so 整備)
#    Rockchip librga-dev パッケージ導入後 ./build で HAVE_LIBRGA=ON になる
sudo apt-get install -y librga-dev || true

# 4. librknnrt 2.x へのアップグレード (HAVE_RKNN_MEM_SYNC=ON で DMA ゼロコピー入力有効化)
#    https://github.com/airockchip/rknn-toolkit2 の runtime/Linux/librknn_api/aarch64/librknnrt.so へ更新

# 5. 実機自律走行本番時のバックグラウンド負荷削減 (GNOME/Xorg 約 340 MB + dsh-web 最大 49% CPU 回収)
#    WebUI (http://<orangepi-ip>:8088) のみで運用する場合はヘッドレス起動を推奨:
#    sudo systemctl set-default multi-user.target
#    (デスクトップに戻す場合: sudo systemctl set-default graphical.target)
```
