# 2026-12-29 シミュレーション ボトルネック調査・改善レポート

- **実施日**: 2026-12-29（計測 19:50–20:39 JST、レポート作成 2026-12-30）
- **対象**: Orange Pi 5 Max（RK3588）実機 / Gazebo `grasp_arena` / `sensor_profile=lite` / `llvmpipe`
- **ブランチ**: `dsh-swarm/sessionfac0f/fixer-my8lp8kn-ddb403`（ベース `9a8273dc`）
- **関連**: [2026-12-14 ボトルネック監査](2026-12-14-orangepi5max-bottleneck-audit.md)、[pitfalls P13](../pitfalls.md)、[実行コマンド](../commands.md)
- **証跡ラベル（AGENTS.md R10）**: **confirmed** = 一次ソースで確認、**measured** = 実測値あり、**★要確認★** = 未取得（隔離箇所を明記）、**✗ 未検証** = 未確認。

> **測定値のばらつき**: RTF は計測窓により 0.5–0.7 の幅で変動し、20 秒単発値の差 < 0.1 は有意扱いしない（verifier #24 の独立再計測）。以下の RTF は特に断らない限り 20 秒の `/clock` 計測値、stall は gz `/stats` の 10 秒前後窓の解析値。

## 1. 目的

`./launch --sim` の既定構成（aarch64 / software GL / `lite` / ヘッドレス）で RTF が 0.55–0.65 に留まり、センサ Hz も RTF に比例して低下していた。原因を実測で切り分け、低リスクな修正を入れ、効果と未検証点を記録する。あわせて GUI/RViz 既定、起動時間、ビルド並列設定を A/B で評価した。

## 2. 環境と測定条件

| 項目 | 内容 |
|---|---|
| 機体 | Orange Pi 5 Max（RK3588 8 コア: Cortex-A55×4 + Cortex-A76×4、RAM 7.7 GiB、Ubuntu 24.04 aarch64） |
| ROS / Sim | ROS 2 Jazzy、Gazebo（ros_gz）、Mesa llvmpipe（OpenGL 4.5） |
| 起動 | `./launch --sim`、`world=grasp_arena`、`sensor_profile=lite`、`with_arm=true`、`with_yolo=false` |
| GL | aarch64 既定の software（llvmpipe）。Panfrost GL 3.3 は Ogre2 描画破損・LiDAR 崩壊のため使わない（P13） |
| 修正前のカメラ | arm_camera 640×360 @ 6 Hz（aarch64 lite の rate 上書き。URDF 既定は 640×360 @ 10 Hz）、base camera 320×240/5 Hz、LiDAR 360 pts/5 Hz |
| 計測 | `/clock` 20 秒（`docs/perf/measure_rtf.py`）、gz `/stats` の step/stall 解析、`ps`/`pidstat`、トピック Hz、WebUI 応答 |
| 生データ | sim-ops worktree `log/`、退避先 `/home/so/Meistar/log/swarm_baseline_20261229_sim-ops/`、`/tmp/meister_prof/`、`/tmp/verifier_stats_final.txt` |

ヘッドレスは `MEISTER_GUI=0 MEISTER_RVIZ=0`、GUI+RViz は明示 ON。特記ない A/B は同一 worktree・同一 world/profile で再起動して取得した。

## 3. 実測ボトルネック 1: arm_camera 描画（measured）

### 3.1 A/B 結果

| 条件（すべて `grasp_arena` / `lite` / `with_yolo=false`） | RTF | gz `/stats` stall | gz server CPU | 全 CPU | 出典 |
|---|---:|---|---:|---:|---|
| GUI+RViz ON、arm=true、cam=6Hz | **0.547** | — | 178%（別途 gz gui 144% + rviz2 111%） | 691% / 800% | #19, #22 |
| ヘッドレス、arm=true、cam=6Hz（修正前既定） | **0.576 / 0.604 / 0.647**（中央値 ~0.59） | 35 回 / 10.8s = **3.2–3.3 回/s**、excess 4.51s = **wall の 42%**、median 131ms、max 234ms | 197%（llvmpipe 8 スレッド ≒120%） | 409% / 800% | #19, #22, #24 |
| ヘッドレス、arm=true、**cam=2Hz**（`MEISTER_ARM_CAMERA_RATE=2`） | **0.823**（`/stats` 累積 **0.889**） | 14 回 / 9.75s = 1.4 回/s、excess 0.83s = **8.5%**、median 84ms | 202%→136%（llvmpipe 1 スレッド 9%） | — | #19, #22, #24 |
| ヘッドレス、**arm=false**（`MEISTER_WITH_ARM=false`） | **0.850–1.000**（20s `/clock` 0.850、10s `/stats` 1.000・stall 0） | 0 回（10s 窓）、累積 0.977–1.000 | 147%（llvmpipe 4 スレッド ≒45%） | container 120% | #19, #22, #24 |
| ヘッドレス、走行中（teleop 20:02:15–28、cam=6Hz） | **0.461** | — | 149–198% | ~400% | #22 |

- 修正前ヘッドレスの追加再計測（旧 launch、明示 GUI0/RVIZ0）: 20s `/clock` RTF **0.508**、同時刻 `/stats` RTF 0.701、stall 3.40 回/s・excess 24.8% wall、gz server 188.7%（#24）。同一設定でも窓により RTF が 0.5–0.7 に振れることを示す。
- 全センサ Hz は RTF に比例して低下する（RTF ~0.5 時: `/clock` 119.2（250Hz×RTF）、`/scan` 2.37（5Hz×RTF）、`/arm_camera/image_raw` 4.12（6Hz×RTF）、`/odom` 13.25、`/tf` 62.7、`/imu/data` 23.87）（#22）。

### 3.2 解釈（confirmed / measured と限界）

- **描画が律速という結論は measured**: `/stats` の p50 step は 4ms で RTF 1.0 相当だが、>20ms の stall が 3.25 回/s 発生し wall の 41.8% を消費（#24 の独立再解析）。rate 6→2 で stall が 3.25→1.44 回/s、excess 41.8%→8.5% に減り、RTF 0.533→0.889（`/stats`）。rate=2 は arm 物理を残したまま改善するため、arm_camera 描画が主レバーである（#19, #24）。
- **stall 頻度 3.2/s ≒ 6Hz×RTF は相関であり因果証明ではない**（#24）。5Hz の LiDAR でも 5×0.55 ≈ 2.75/s と近いが、A/B(4) でも LiDAR は駆動して stall 0 だったため、LiDAR が大ストール源ではない根拠は「A/B と購読ゲート」である（周波数一致ではない）。
- **arm=false の 0.85–1.00 は「arm_camera を残して RTF が直った」ではない**（#24）。gz-sensors8 の `CameraSensor::Update` は publisher の接続・imageEvent・saveImage のいずれも無ければ `Render()` を呼ばずに return する（`CameraSensor.cc:488-495`、Render は :514）。arm=false では `sim_target_detector` が起動せず `/arm_camera/image_raw` の購読者が居ないため、URDF に 640×360@6Hz が残っていても描画自体が止まる。したがって A/B(4) は**カメラ描画の因果を支持**するが、arm 物理・購読者個別の寄与は分離していない（**★要確認★**）。
- arm=false の 0.850（20s `/clock`）と 1.000（10s `/stats`）の差は窓・過渡の可能性があり、条件代表値として単独引用しない（#24、**★要確認★**）。

### 3.3 lite 既定の設計

rate=2 は RTF 0.82–0.89 で目標圏だが、実効フレームレートは ~1.8 fps（0.889×2）となり把持用途では低い。そこで画素側を下げつつ 4 Hz を維持する:

| 項目 | 修正前 lite | 修正後 lite | 比率 |
|---|---:|---:|---:|
| 解像度 | 640×360（16:9） | **320×240（4:3）** | 画素 1/3 |
| rate | 6 Hz | **4 Hz** | 2/3 |
| 画素吞吐 | 1,382,400 px/s | **307,200 px/s** | **2/9（1/4.5）** |

4 Hz は `auto_grasp_node` の IBVS が新規 3 フレームを 1.2 秒 deadline で収集する制約（`auto_grasp_node.cpp`）を満たすため。実効 ~3.2–3.6 fps（RTF 0.8–0.9 想定）で従来既定（6 Hz × RTF 0.58 ≈ 3.5 fps）と同等を狙う。ただし **320×240@4 の実測 RTF・stall・実効 Hz は本レポート執筆時点で未取得（✗ 未検証、sim-ops 計測待ち）**。

## 4. 実測ボトルネック 2: GUI + RViz の浪費（measured）

| 条件 | 全 CPU | gz gui | rviz2 | メモリ | RTF | 出典 |
|---|---:|---:|---:|---|---:|---|
| GUI+RViz ON、arm=true、cam=6Hz | 691% | 144% | 111% | used 3.4–3.5GB / avail 4.4–4.5GB | 0.547 | #19, #22 |
| ヘッドレス、arm=true、cam=6Hz | 409% | 0 | 0 | used 2.6–2.8GB / avail 5.1–5.3GB | 0.576–0.647 | #19, #22 |

- GUI+RViz は **255%（8 コアの 32%）+ 約 0.8GB** を消費するが、RTF 効果は **+0.05–0.10 のみ**（measured）。CPU/メモリ/熱の純損失であり、RTF 改善の主レバーではない（#19, #22）。
- 既定オフ化の実地確認（sim-ops #26、DISPLAY=:0 のまま `MEISTER_GUI`/`MEISTER_RVIZ` 未設定）: 起動 7.01 秒、`gz sim gui` 0 プロセス・`rviz2` 0 プロセス、idle RTF 20s **0.563**（旧ヘッドレス域と同等）。opt-in（`MEISTER_GUI=1 MEISTER_RVIZ=1`）では起動 8.42 秒、gz gui 132%・rviz2 105% が実在することを確認（measured）。
- 以前の「GUI 66% / RViz 34%」という記録は、2026-11-20 の **当時も llvmpipe の GL コンテキスト**での step 1ms・RTF≈0.2 条件下で GUI/RViz を切ったときの節約量であり、今回の絶対使用率（step 4ms）とは条件が異なる（confirmed: `5fd7f2d4:docs/bench/2026-11-20-cpu-analysis.md`、#31）。`docs/migrated-comment-knowledge.md:138` を条件付きの記述に訂正した。

## 5. 起動時間（measured）

| 条件 | 起動（呼び出し→`nav2_ready:true`） | 内部計測 | 出典 |
|---|---:|---:|---|
| 初回、GUI+RViz ON（arm=true, rate6） | **23.1s** | 9.2s | #8 |
| 2 回目以降、ヘッドレス（arm=true, rate6） | 7.81s | 5.9s | #8, #21, #22 |
| ヘッドレス rate=2 | 7.12s | 5.3s | #21, #22 |
| ヘッドレス arm=false | 6.30s | 4.6s | #21, #22 |
| 最終ヘッドレス既定（旧 launch） | 5.96s | 5.6s | #21, #22 |
| 既定 GUI/RViz off 実装後（DISPLAY=:0 / env 未設定） | 7.01s | 5.2s | #26 |
| opt-in GUI=1/RVIZ=1 | 8.42s | — | #26 |

- 初回 23.1s のうち **~14.1s は `.meister_component_container` / `.meister_gz_fast_start.so` / launch plan の初回生成**。2 回目以降は plan キャッシュで 6–8 秒に短縮される（#8, #22, #26）。
- 起動はボトルネックではない。plan キャッシュのキーは ECO/EXTRA 引数非空時に `LAUNCH_ARGS` の checksum を含むため、カメラ引数の変更で古い plan は再利用されない（#31 の launch 確認）。

## 6. ビルド A/B と revert（measured / confirmed）

`ecf478f4`（colcon fallback の per-package job budget: `WORKERS=4` で `jobs/pkg=2`、`-l` なし）を、main の従来方式（`-j8 -l8`）とクリーンビルドで比較した（sim-ops、sim 停止、同フラグ、各 run 専用の空 `CCACHE_DIR`、loadavg 待機後、順序 new→old）。

| 条件 | wall | 平均 CPU | 最大 RSS | rc | 出典 |
|---|---:|---:|---:|---:|---|
| 旧（main、`-j8 -l8`） | **536.26s**（8:56.25） | 455% | 2,278,064 KB | 0 | `log/build_ab_old*` |
| 新（`ecf478f4`、jobs/pkg=2、`-l` なし） | **573.60s**（9:33.58） | 298% | 2,279,508 KB | 0 | `log/build_ab_new*` |

- 新方式は **+37.34 秒（約 7% 遅い）**。ビルドは両方成功（rc=0）。各 run は専用の空 `CCACHE_DIR` で実行する手順だったが、取得できた ccache 統計は old が 0 hits / 119 misses、new は `Local storage: 0.0` のみで内訳が無い。new が実際に空キャッシュを使ったかを含む公平性確認は verifier #37 の対象（**★要確認★**）。改善の証拠は得られなかった（measured）。
- 新方式は平均 CPU 使用率が低い（298% vs 455%）が wall は長い。最適化の余地は **依存 DAG の直列尾部**（webnav 4:59 → autonomy 1:13 → moveit_config 2:10、`package.xml` 依存と `.ninja_log` 解析で confirmed、#24）にあり、**`-l8` 除去は効果なし**というのが A/B の結論。`ecf478f4` はコミット `3c0502ee` で revert した（build は main と同一に戻る）。
- 参考: sim-ops 初回の build 基線は 515.9s・平均 442%・最大 RSS 2.2GiB（#8）。クリーン A/B とは条件が異なる run なので直接比較しない。
- A/B ログ: sim-ops worktree `log/build_ab_{old,new}{.log,_result.txt,_ccache.txt,_loadavg.txt}`。順序・ページフォルト差を含む公平性の最終検証は verifier のレビュー対象（#37）。

## 7. 修正内容

| 修正 | ファイル | コミット |
|---|---|---|
| software GL 時は GUI/RViz を既定オフ（明示 `MEISTER_GUI=1` / `MEISTER_RVIZ=1` で opt-in、hardware GL は不変） | `launch:460-468` | `b39d5786` |
| lite の arm_camera を **320×240 @ 4 Hz** に。`MEISTER_ARM_CAMERA_WIDTH/HEIGHT/RATE` の明示 env が最優先、full は 640×360@10 のまま | `launch:485-500,506` | `807c4c96` |
| arm_camera 引数を `mapping_nav → robot_state_publisher → xacro` に配線。URDF は `simulation.launch.py` ではなく robot_state_publisher が生成し、simulation は `/robot_description` を spawn するだけ（confirmed） | `mapping_nav.launch.py:60-96,165-186`、`robot_state_publisher.launch.py:20-32`、`virtual_arm.urdf.xacro:20-22,326-333` | `807c4c96` |
| auto_grasp の `image_width/height` を実描画解像度で上書き。K は width+hfov から `fx=fy`、`cx/cy` を導出するため一致 | `mapping_nav.launch.py:128-139`、`auto_grasp_mobile_sim.yaml:42-48` | `807c4c96` |
| sim_target_detector の `min_area_px` / `overhead_roi_radius_px` を width<640 でスケール（320×240 で 180→45 / 180→90、角度等価）。width>640 は C++ の `res_scale` に委譲（二重スケール防止） | `mapping_nav.launch.py:90-96` | `807c4c96`, `d70ddfd4` |
| 320×240 の 4:3 化（垂直 FoV 52.24°→66.35°）、絶対 px パラメータ（`align_pixel_tolerance_px=2.5`, `max_pixel_jump=75.0`、C++ 既定 1.5/35.0）・`self_mask_bottom_ratio=0.30` の角度換算変化を注記（★要確認★） | `auto_grasp_mobile_sim.yaml:45-48` | `807c4c96`, `5101e922` |
| docs: GL/GUI 既定訂正、CPU 数値の条件付き訂正、arm_camera env 追記 | `docs/commands.md:73-97`、`docs/perf/README.md`、`docs/migrated-comment-knowledge.md:138`、[2026-12-14 audit](2026-12-14-orangepi5max-bottleneck-audit.md) | `45612f93`, `74b0a57b`, `5101e922` |
| build の per-package job budget を revert（A/B で改善なし） | `build` | `3c0502ee`（`ecf478f4` を revert） |

### 7.1 意図した挙動差

- lite の 320×240@4 は **全アーキテクチャ**に適用される（従来の aarch64 限定 rate=6 分岐は撤去）。x86 の lite も 640×360@10 → 320×240@4 になる。
- `MEISTER_ECO=1` は従来どおり `MEISTER_SIM_PROFILE` 既定 lite / GUI・RViz off を維持するが、rate=6 固定は撤去。ECO で明示的に `MEISTER_SIM_PROFILE=full` を指定した場合は 640×360@10 になる（旧 6Hz 固定から変化）。
- いずれも意図として受理済み（#32）。`docs/commands.md:93-97` に明記。

### 7.2 把持・検出パラメータの整合と残存リスク

- **K 整合（confirmed）**: カメラの `CameraInfo` publisher は無く、`CameraIntrinsics` は `fx = width/(2 tan(hfov/2))`、`fy = fx`、`cx=(w-1)/2`、`cy=(h-1)/2`（`eye_in_hand_kinematics.hpp:19-35`）。`auto_grasp_node` は yaml の 640/360 を launch 引数の 320/240 で上書きし、`hfov=1.4338 rad` は URDF と一致。`sim_target_detector` は実画像の cols/rows から intrinsics を生成する（`sim_target_detector.cpp:549`）。
- **4:3 化の影響（★要確認★）**: 水平 FoV 82.15° を固定したまま解像度比が 16:9→4:3 になるため、垂直 FoV は **52.24°→66.35°** に広がる（`fx` 367.14→183.57）。見える範囲（アーム自身・床面）が変わり、絶対 px パラメータ（`align_pixel_tolerance_px=2.5`、`max_pixel_jump=75.0`）がカバーする角度は約 2 倍になり、`self_mask_bottom_ratio=0.30` がマスクする角度も広がる。把持成功率・収束精度の回帰は **未実施（★要確認★）**。
- 検出閾値（`min_area_px` 45 / `overhead_roi_radius_px` 90）と ROI は 640×360 と角度等価になるよう補正済み（#31 の static review で confirmed）。既存の `test_vision_hybrid.cpp` は 640×360 を明示使用しており、今回の launch 変更の影響を受けない（confirmed、#31）。

## 8. 未検証・今後の課題

- **320×240 @ 4 Hz の実測**（RTF、stall、`/arm_camera/image_raw` 実効 Hz、auto_grasp の実効 `image_width/height`、rate 2/6 上書き）: 本レポート執筆時点で sim-ops 計測待ち（**✗ 未検証**）。
- **把持回帰**（320×240 の検出精度、IBVS 3 フレーム/1.2s、px 許容・self-mask の角度変化）: **★要確認★**。
- **width>640 上書きの実挙動**: launch 側は width<640 のみ補正し C++ の `res_scale` に委譲する論理を static 確認したが、実起動での確認は未実施（**★要確認★**、#33）。
- **走行中の RTF 低下（0.461）の物理的原因**: 接触物理・arm 5 関節の寄与は未分離（**★要確認★**）。`grasp_arena.sdf:7` の `max_step_size=0.004` を 0.01 にする案は未検証（**✗ 未検証**）。
- **arm 物理 / 購読者の個別寄与**: arm=false はカメラ描画も止まるため分離できていない（**★要確認★**、#24）。
- **vision 20–30Hz / detection_node**: `with_yolo=false` かつ ONNX モデル未配置で未検証（**✗ 未検証**）。
- **build A/B の公平性**: 順序（new→old）やページフォルト差を含む最終レビューは verifier 依頼中（#37）。それでも「新方式が約 7% 遅い」という measured 結果と revert 判断は記録済み。
- **hardware GL の性能記録**: 2026-12-29 訂正で撤回済み。Panfrost GL 3.3 は描画破損・LiDAR 崩壊のため既定にしない（P13）。

## 9. 出典

- 作業ボード記録: #8（初回起動・基線）、#19（A/B 実測）、#21（起動時間まとめ）、#22（runtime-profile 集計）、#24（verifier 独立再解析・静的レビュー）、#26（GUI/RViz 既定 off/opt-in 実測、build A/B 条件）、#31（320×240 static review、F1/F2/F3）、#32（意図した挙動差の受理）、#33（F1/F3/docs 修正）。#37 は build A/B と最終修正のレビュー依頼。
- 一次ソース: `launch`、`ros/src/umeonigiri_autonomy/launch/mapping_nav.launch.py`、`ros/src/umeonigiri_autonomy/launch/robot_state_publisher.launch.py`、`ros/src/umeonigiri_autonomy/launch/simulation.launch.py`、`ros/src/umeonigiri_description/urdf/virtual_arm.urdf.xacro`、`ros/src/umeonigiri_moveit_config/config/auto_grasp_mobile_sim.yaml`、`ros/src/umeonigiri_moveit_config/src/{sim_target_detector,auto_grasp_node}.cpp`、`ros/src/umeonigiri_moveit_config/include/umeonigiri_moveit_config/eye_in_hand_kinematics.hpp`、`ros/src/umeonigiri_autonomy/worlds/grasp_arena.sdf`、`docs/commands.md`、`docs/migrated-comment-knowledge.md`。
- 計測ログ: `/home/so/.dsh/swarm-workspaces/sessionfac0f/sim-ops-my8kt7ie-28ab9b/log/`（`launch_sim_swarm_*.log`、`build_ab_{old,new}{.log,_result.txt,_ccache.txt,_loadavg.txt}`）、`/home/so/Meistar/log/swarm_baseline_20261229_sim-ops/`、`/tmp/meister_prof/`、`/tmp/verifier_stats_final.txt`。
- ビルド旧方式の出典: **旧** = main（`9a8273dc`）の `build`、**新** = `ecf478f4`。A/B は 2026-12-29 20:19–20:39 JST、cold ccache。
- 参考（履歴）: `5fd7f2d4:docs/bench/2026-11-20-cpu-analysis.md`（旧 GUI/RViz 66%/34% の条件）。
