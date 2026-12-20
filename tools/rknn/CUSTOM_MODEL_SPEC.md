# Orange Pi 5 Max (RK3588) カスタム YOLO モデル作成・変換仕様書

`umeonigiri_vision`（`yolo_grasp_node` / `rknn_yolo.cpp`）にそのまま載せ替えられるカスタムモデルの要件と変換手順です。

---

## 1. モデルアーキテクチャ・入出力仕様

| 項目 | 仕様（必須・推奨） |
|---|---|
| **ベースモデル** | Ultralytics **YOLO11 (`yolo11m.pt` / `yolo11s.pt`)** または **YOLOv8 (`yolov8m.pt` / `yolov8s.pt`)** の物体検出モデル（Detect タスク）<br>※ `yolo11m` は Orange Pi 3コア NPU で 25.0 Hz / CPU 17.9% 実証済み。単フレーム遅延を半分（33.6 ms）にしたい場合は `yolo11s` |
| **非対応モデル** | Seg / OBB / Pose / 分類モデル、DFL 16-bin を持たない検出ヘッド（例: YOLOv10, RT-DETR） |
| **入力テンソル** | 1入力、`[1, 3, 640, 640]`（NCHW / 正方形 640×640）、RGB、画素値 `0..255`（RKNN 側で `mean=[0,0,0], std=[255,255,255]` 正規化） |
| **出力テンソル（Rockchip 9出力形式）** | 3スケール（stride 8 / 16 / 32 → `80×80`, `40×40`, `20×20`）× 各3テンソル = 計9出力（`export_yolo_rknn_onnx.py` が自動変換）<br>・`reg_i`: `[1, 64, H, W]`（DFL 16bin × 4辺の raw logits）<br>・`cls_i`: `[1, N, H, W]`（Sigmoid 適用済みクラス確率。クラス数 `N` は 1〜65535 の任意数に自動対応）<br>・`sum_i`: `[1, 1, H, W]`（クラス和を `[0, 1]` にクリップした空セル枝刈り用テンソル） |
| **量子化形式** | `rknn_yolo.cpp` は以下すべてにネイティブ対応:<br>・`--quant i8`（INT8 / w8a8：最速・推奨デフォルト）<br>・`--quant hybrid`（バックボーン INT8 ＋ 検出ヘッド FP16：スコア精度重視）<br>・`--quant fp16`（全層 FP16：`yolo11s` で ~38 FPS 理論上限） |
| **OPSET** | ONNX Opset 12（`export_yolo_rknn_onnx.py` デフォルト） |

---

## 2. 学習データセット仕様（実機精度を最大化するポイント）

- **撮影カメラ・解像度**: 実機カメラ（EMEET SmartCam C960）の **16:9（`640x360` または `1280x720`）** で撮影。`exposure_dynamic_framerate=0`（30 FPS 固定）状態で撮るとモーションブラーのないデータになります。
- **撮影枚数目安**:
  - 1〜5 クラスなら **200〜500 枚**（クラスあたり 80 枚以上）で実用精度が出ます。
  - **真上〜斜め上（eye-in-hand 視点）** を中心に、接近時（大サイズ）と遠距離（小サイズ）の両方を含めてください。
  - **背景のみ（対象物が写っていない画像）を全体の 10〜15%** 混ぜると、競技場床や壁の誤検出が激減します。
- **アノテーション形式**: 標準 YOLO 形式（1画像につき同名 `.txt`、1行 `class_id cx cy w h` の `[0,1]` 正規化座標）。
- **ラベルファイル**: `ros/src/umeonigiri_vision/config/custom_labels.txt` のように **1行1クラス名（クラス ID 0 から昇順、空行なし）** で作成します。
- **推奨学習コマンド（Linux PC / GPU）**:
  ```bash
  yolo detect train \
    model=yolo11m.pt \
    data=dataset.yaml \
    imgsz=640 \
    epochs=120 \
    batch=16 \
    close_mosaic=15 \
    degrees=180 \
    fliplr=0.5 \
    flipud=0.5 \
    hsv_h=0.015 hsv_s=0.6 hsv_v=0.4 \
    scale=0.5
  ```
  ※ 真上カメラ視点の物体は回転・上下反転しても同一物体なので `degrees=180`, `flipud=0.5` が特に効きます（向きに意味がある物体だけ `degrees=15`, `flipud=0.0` に落としてください）。

---

## 3. RKNN 変換手順（`.pt` → `.onnx` → `.rknn`）

### Step 1: Linux PC で Rockchip 9出力 ONNX へエクスポート
```bash
cd /home/so/Meister
python3 tools/rknn/export_yolo_rknn_onnx.py \
  --model /path/to/best.pt \
  --out /tmp/custom-yolo11m.onnx \
  --imgsz 640
scp /tmp/custom-yolo11m.onnx so@orange-pi:/tmp/
```

### Step 2: キャリブレーション画像リスト作成（Orange Pi 上）
学習に使った **実機カメラ画像から 50〜100 枚** を選び、絶対パスを 1 行ずつ書いた `calib.txt` を作ります（実環境と同じ照明・対象物を含めるのが重要）。
```bash
ls -1 /tmp/calib_images/*.jpg | head -n 80 > /tmp/calib.txt
```

### Step 3: Orange Pi で RKNN 変換
※ Orange Pi のシステム Python（`rknn-toolkit2 2.5.0`）をそのまま使います（`ultralytics` は Orange Pi に入れないこと）。
```bash
cd /home/so/Meister
# 標準 INT8（推奨）
python3 tools/rknn/convert_yolov8.py \
  --onnx /tmp/custom-yolo11m.onnx \
  --dataset /tmp/calib.txt \
  --quant i8 \
  --out ros/src/umeonigiri_vision/models/yolo11m-zoo.rknn

# 出力ヘッドだけ FP16 に残すハイブリッド量子化を試す場合
python3 tools/rknn/convert_yolov8.py \
  --onnx /tmp/custom-yolo11m.onnx \
  --dataset /tmp/calib.txt \
  --quant hybrid \
  --out ros/src/umeonigiri_vision/models/yolo11m-zoo.rknn
```

---

## 4. 配備と実行時チューニング

1. **自動優先ロード**: `ros/src/umeonigiri_vision/models/` に `yolo11m-zoo.rknn` として置けば `./launch` が自動選択します。
2. **カスタムラベル適用**: `pc_vision.launch.py` の `labels`（または `ros/src/umeonigiri_vision/config/coco_labels.txt` を差し替え）と、`auto_grasp_real.yaml` の `target_classes` を一致させます（現在は `["*"]` で全クラス把持対象）。
3. **実行中の動的チューニング（ノード再起動不要）**:
   ```bash
   # 把持直前に中央 50% を高解像度ズーム推論＆しきい値緩和
   ros2 param set /yolo_grasp roi_zoom_ratio 0.5
   ros2 param set /yolo_grasp conf 0.30

   # 走行モードへ戻す（全体視野・誤検出抑制）
   ros2 param set /yolo_grasp roi_zoom_ratio 1.0
   ros2 param set /yolo_grasp conf 0.45

   # 競技場照明に合わせて手動露出・WB 固定（例）
   ros2 param set /yolo_grasp camera_exposure 120
   ros2 param set /yolo_grasp camera_wb_temp 4800
   ```
