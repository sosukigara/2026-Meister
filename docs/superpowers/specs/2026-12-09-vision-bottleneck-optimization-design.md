# Vision Bottleneck Optimization & Class-Agnostic Overhead Grasp Detection Design

Date: 2026-12-09
Branch: `feat/vision-hybrid-opt`
Scope: `umeonigiri_vision`, `umeonigiri_moveit_config`

## 1. Intent & Why

実機（Orange Pi 5 Max RK3588 + 4-DOF アーム + 手先単眼カメラ）が到着した際に、追加学習なしで即座に成功する画像認識パイプラインを構築する。

- **対象**: 教室などの屋内床に落ちているありとあらゆる物体（ペットボトル、約 3 cm のキャップ、ごみくず、その他未知の小物）。特定クラス（ゴミのみ等）に限定しない。
- **動作フロー**: 走行中もアームを前方に伸ばして真下（地上約 50 cm）を常時監視 → 物体を検知したら即停止 → 複数ある場合は**現在地点（ロボット基準）から一番近い物体**を優先 → 真上 IBVS 位置合わせ → 垂直降下・把持。
- **目標**: 検出の確実性（Recall / Precision）と中心点精度を最大化しつつ、Nav2 / SLAM 同時稼働を圧迫しない最小 CPU 負荷・最小遅延を達成する。

## 2. Goals, Non-Goals, Anti-Goals

### Goals
1. **再学習ゼロ・クラス非依存ハイブリッド検出**: 既存 YOLO（透明ペットボトル等の意味的検出）と、超軽量 Lab 色度＋局所輝度前景検出（COCO 外のごみくず・色付きキャップ検出）を相補的に融合する。
2. **CPU 負荷・遅延の抜本削減**: 二重リサイズ・二重 Canny・毎候補フル解像度 Lab 把持幾何計算・重複 `ComputeGrasp`・FastSAM フル画像二重アップサンプルを排除する。
3. **現在地点最短優先**: 複数候補をロボット基準の 2D 距離 `hypot(bx, by)` 昇順で優先付けする。
4. **誤停止防止と取りこぼし防止の両立**: 影・床模様・巨大物・単発ノイズを弾きつつ、平たいごみくず（低視差）や背の高いペットボトル（視差拡大）を誤除外しない。
5. **高精度な中心点抽出**: ターゲット ROI 内のネイティブ解像度サブピクセル重心＋時間平滑化により、IBVS 収束時の中心点ジッタを抑える。

### Non-Goals
- 新規カスタムデータセットでのモデル再学習（将来 1 クラスモデルへ差し替え可能な構造は維持する）。
- 実機ハードウェアの物理キャリブレーション値確定（`geometry_verified: false` の安全ゲートは維持する）。

### Anti-Goals
- 78 mm の厳密な幾何サイズカットオフで立ったペットボトル（カメラ接近による見かけ拡大）を弾き落とすこと。
- 視差（Parallax）ハードゲートで平たいごみくずやキャップを走行中に捨ててしまうこと。
- 既存の `umeonigiri_vision` / `umeonigiri_moveit_config` の契約・トピック名・既存テストを壊すこと。

## 3. Approaches Considered

1. **1 クラス汎用 YOLO-seg 自前学習**: 単発遅延 ~10 ms で最速だが、大規模データセット統合・学習コストが大きく立ち上がりが遅い。
2. **FastSAM-x 低解像度単体**: 再学習不要だが、YOLOv8x バックボーンのため単発遅延（35–55 ms）と床過分割がネック。
3. **学習ゼロ・補完ハイブリッド＋2 段精密化（採用）**:
   - 走行中は既存軽量 YOLO ＋ 超軽量 1 パス Lab/輝度前景検出（`<= 240 px` 幅）を融合し、粗サイズフィルタ＋`/map` 壁除外＋下部自機マスク＋時間確認で即停止判定。
   - 停止後の `VISUAL_ALIGN`（IBVS）時は中央 ROI ロック＋ネイティブ解像度サブピクセル重心（＋オンデマンド FastSAM ROI マスク）で中心点を高精度にロック。

## 4. Detailed Design

### 4.1 `VisualLandmarkDetector` 高速・影耐性 Lab+輝度前景検出 (`visual_landmark_detector.hpp`)
- **単一ダウンサンプル**: `detect_structural_landmarks` で `<= 240 px` 幅へ 1 回だけ縮小（`sim_target_detector` 側の `1920 -> 640 -> 320` 二重リサイズを廃止）。
- **Lab 色度＋局所輝度前景**:
  - 縮小画像で `cv::cvtColor(BGR -> Lab)` を行い、`a, b` チャンネルの中央値（床の支配色）からの距離 $\Delta C = |a - a_{\text{bg}}| + |b - b_{\text{bg}}|$ を計算する。影は輝度 $L$ のみ低下し色度がほぼ不変なため、床と同輝度の色付きキャップ・ごみくずを影と分離して検出できる。
  - 既存の局所背景差分（明物体）＋急峻エッジ付き暗物体（`Canny` は 1 回に統合）と OR 融合し、モフォロジー回数を最小化する。
- **ネイティブ解像度サブピクセル重心**: 候補 ROI 内のみ元解像度で重み付き重心（輝度差＋色度差）を算出し、中心点精度を向上させる。

### 4.2 `sim_target_detector.cpp` フィルタ刷新・最短距離ソート・時間確認
- **非破壊 Parallax ブースト**: `parallax_hard_gate`（既定 `false`）を導入。`false` 時は視差ありの立体物にスコアブースト（`+0.08`）のみ行い、平たいごみくずを捨てない。
- **緩い粗サイズフィルタ**: `strict_grasp_width_gate`（既定 `false`）、`min_box_width_ratio`（既定 `0.015`）、`max_box_width_ratio`（既定 `0.45`）、`coarse_max_object_width_m`（既定 `0.22` m）を導入。立ったペットボトルを通しつつ、床・壁・机・点ノイズを除外する。
- **把持幾何計算の省負荷化**: `extract_class_agnostic_grasp_geometry` は `VISUAL_ALIGN` 中または `strict_grasp_width_gate` 有効時・上位ターゲットのみに限定する。
- **現在地点最短距離優先ソート**: 関節角が有効なときは各候補の床面 3D 座標 `(bx, by)` から `hypot(bx, by)` 昇順に並べ替え、先頭（最短物体）を最優先ターゲットとする。
- **時間的一貫性フィルタ (`TemporalLandmarkFilter`)**: 新規ヘッダ `temporal_landmark_filter.hpp` に切り出し（R1 準拠）、走行中（`SEARCHING`）は連続 `confirm_frames`（既定 `2`）フレーム観測された候補のみ出力して誤停止を防止し、`VISUAL_ALIGN` 中は遅延ゼロで即時通過＋適応 EMA 平滑化を行う。

### 4.3 `yolo_grasp_node.cpp` & `rknn_fastsam.cpp` の CPU 負荷削減
- `yolo_grasp_node.cpp`:
  - `compute_grasp_in_node` パラメータ（既定 `true`、ただし `auto_grasp.launch.py` から `sim_target_detector` 併用時は `false` を渡して二重計算を排除）。
  - `kDilateKernel` の静的キャッシュ化、`ComposeAndPublish` の単一ロック化、購読者ゼロ時の `Publish` 完全スキップ。
- `rknn_fastsam.cpp`:
  - `SegmentBestMask` でプロトタイプ空間からフル解像度への 2 段 `cv::resize` を廃止し、ターゲット ROI に対応するプロトタイプ領域のみ直接 ROI サイズへアップサンプルして `mask_out` に書き込む（CPU 時間・メモリ帯域を大幅削減）。

## 5. Verification Plan
1. `colcon build --packages-up-to umeonigiri_moveit_config`（ゼロエラー・ゼロ新規警告）。
2. 新規・既存 gtest 実行（`umeonigiri_vision`, `umeonigiri_moveit_config` 全件パス）：
   - 教室床（照明ムラ＋濃い影）上の色付き 3 cm キャップ・明物体・暗物体検出＆影の非検出
   - 巨大物体・点ノイズの粗サイズ除外と、立ったペットボトル相当サイズ（~110 mm 見かけ）の非除外
   - 複数物体のロボット基準最短距離優先ソート
   - `TemporalLandmarkFilter` の単発ノイズ除去・連続確定・IBVS 即時通過
   - `detect_structural_landmarks` の 640×360 フレーム処理時間ベンチマーク
3. `git diff main...HEAD` レビュー（R6）後、`main` へマージして `origin/main` へプッシュ。
