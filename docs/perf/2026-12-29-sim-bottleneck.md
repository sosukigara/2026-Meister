# 2026-12-29 シミュレーション ボトルネック調査・改善レポート

- **実施日**: 2026-12-29（計測 19:50–20:39 JST）および 2026-12-30（320×240@4 実測・verifier 独立再計測 10:33–10:44 JST）。レポート追補 2026-12-30。
- **対象**: Orange Pi 5 Max（RK3588）実機 / Gazebo `grasp_arena` / `sensor_profile=lite` / `llvmpipe`
- **ブランチ**: `dsh-swarm/sessionfac0f/fixer-my8lp8kn-ddb403`（ベース `9a8273dc`）
- **関連**: [2026-12-14 ボトルネック監査](2026-12-14-orangepi5max-bottleneck-audit.md)、[pitfalls P13](../pitfalls.md)、[実行コマンド](../commands.md)
- **証跡ラベル（AGENTS.md R10）**: **confirmed** = 一次ソースで確認、**measured** = 実測値あり、**★要確認★** = 未取得（隔離箇所を明記）、**✗ 未検証** = 未確認。

> **測定値のばらつき**: RTF は計測窓・姿勢により 0.5–0.84 の幅で変動し、20 秒単発値の差 < 0.1 は有意扱いしない（verifier #24/#40）。特に 320×240@4 は idle 標準姿勢で 0.711、把持トリガ後の `look_floor` 姿勢で 0.786–0.842 と姿勢依存の可能性がある（#40）。以下の RTF は特に断らない限り 20 秒の `/clock` 計測値、stall は gz `/stats` の 10 秒前後窓の解析値。

## 1. 目的

`./launch --sim` の既定構成（aarch64 / software GL / `lite` / ヘッドレス）で RTF が 0.55–0.65 に留まり、センサ Hz も RTF に比例して低下していた。原因を実測で切り分け、低リスクな修正を入れ、効果と未検証点を記録する。あわせて GUI/RViz 既定、起動時間、ビルド並列設定を A/B で評価し、2026-12-30 に修正後 lite（320×240@4）の実測と verifier 独立再計測で効果を確認した。

## 2. 環境と測定条件

| 項目 | 内容 |
|---|---|
| 機体 | Orange Pi 5 Max（RK3588 8 コア: Cortex-A55×4 + Cortex-A76×4、RAM 7.7 GiB、Ubuntu 24.04 aarch64） |
| ROS / Sim | ROS 2 Jazzy、Gazebo（ros_gz）、Mesa llvmpipe（OpenGL 4.5） |
| 起動 | `./launch --sim`、`world=grasp_arena`、`sensor_profile=lite`、`with_arm=true`、`with_yolo=false` |
| GL | aarch64 既定の software（llvmpipe）。Panfrost GL 3.3 は Ogre2 描画破損・LiDAR 崩壊のため使わない（P13） |
| 修正前のカメラ | arm_camera 640×360 @ 6 Hz（aarch64 lite の rate 上書き。URDF 既定は 640×360 @ 10 Hz）、base camera 320×240/5 Hz、LiDAR 360 pts/5 Hz |
| 修正後 lite カメラ | arm_camera 320×240 @ 4 Hz（2026-12-30 の実測で URDF の width/height/update_rate を確認）。full は 640×360 @ 10 Hz のまま |
| 計測 | `/clock` 20 秒（`docs/perf/measure_rtf.py`）、gz `/stats` の step/stall 解析、`ps`/`pidstat`、トピック Hz、WebUI 応答 |
| 生データ | sim-ops worktree `log/`、退避先 `/home/so/Meistar/log/swarm_baseline_20261229_sim-ops/`、`/tmp/meister_prof/`、`/tmp/verifier_stats_final.txt` |

ヘッドレスは `MEISTER_GUI=0 MEISTER_RVIZ=0`、GUI+RViz は明示 ON。特記ない A/B は同一 worktree・同一 world/profile で再起動して取得した。

## 3. 実測ボトルネック 1: arm_camera 描画（measured）

### 3.1 A/B 結果

| 条件（すべて `grasp_arena` / `lite` / `with_yolo=false`） | RTF | gz `/stats` stall | gz server CPU | 全 CPU | 出典 |
|---|---:|---|---:|---:|---|
| GUI+RViz ON、arm=true、cam=6Hz | **0.547** | — | 178%（別途 gz gui 144% + rviz2 111%） | 691% / 800% | #19, #22 |
| ヘッドレス、arm=true、cam=6Hz（修正前既定） | **0.576 / 0.604 / 0.647**（中央値 ~0.59） | 35 回 / 10.8s = **3.2–3.3 回/s**、excess 4.51s = **wall の 42%**、median 131ms、max 234ms | 197%（llvmpipe 8 スレッド ≒120%） | 409% / 800% | #19, #22, #24 |
| ヘッドレス、arm=true、**lite 320×240@4**（修正後既定、2026-12-30） | idle 標準姿勢 **0.711**（`/stats` 累積 0.760）。`look_floor` 姿勢の verifier 再計測 **0.786**（`/clock`）/ **0.842**（`/stats`）→ **0.71–0.84（姿勢/窓依存）** | idle: 31 回 / 10.24s = **3.03 回/s**、stall wall **22.2%**、excess 21.0%、median 52ms、max 134ms。`look_floor`: 19 回 / 10.78s = 1.76 回/s、excess 12.6%、median 64ms、max 103ms | 171%（idle） | — | #39, #40 |
| ヘッドレス、arm=true、**cam=2Hz**（`MEISTER_ARM_CAMERA_RATE=2`、640×360） | **0.823**（`/stats` 累積 **0.889**） | 14 回 / 9.75s = 1.4 回/s、excess 0.83s = **8.5%**、median 84ms | 202%→136%（llvmpipe 1 スレッド 9%） | — | #19, #22, #24 |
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

4 Hz は `auto_grasp_node` の IBVS が新規 3 フレームを 1.2 秒 deadline で収集する制約（`auto_grasp_node.cpp`）を満たすため。実測の実効カメラは **3.0–3.5 fps**（RTF 0.71–0.84、§3.4）で、従来既定（6 Hz × RTF 0.58 ≈ 3.5 fps）と同程度だが旧 lite の 4.12 Hz より低い。

### 3.4 320×240@4 の実測（2026-12-30、measured）

2026-12-30 10:33–10:44 JST、sim-ops の新既定（`MEISTER_GUI`/`MEISTER_RVIZ` 未設定、`DISPLAY=:0`、lite 320×240@4）と verifier の独立再計測（#39, #40）。

| 項目 | 結果 |
|---|---|
| URDF 実効値 | arm_camera width=320 / height=240 / update_rate=4 / hfov=1.4338（confirmed） |
| rate 上書き | `MEISTER_ARM_CAMERA_RATE=2` → 320×240@2、`=6` → 320×240@6（バナー・URDF とも実測。明示 rate が lite 既定 4 に優先） |
| RTF（idle 標準姿勢） | `/clock` 20s **0.711**（wall 20.017s / sim 14.240s）、`/stats` 10.243s cum **0.760**（1939 msgs / sim 7.784s） |
| RTF（`look_floor` 姿勢、verifier 独立再計測） | `/clock` 20s **0.786**（3933 msgs / sim 15.728s）、`/stats` 10.775s **0.842**（2260 msgs / sim 9.072s）→ 最終構成は **0.71–0.84（姿勢/窓依存）** |
| `/stats` stall（idle） | 31 回 / 10.243s = **3.03 回/s**、stall wall 2.274s = **22.2%**、excess 2.150s = 21.0%、dur median 52ms / max 134ms / mean 73ms、gap median 256ms |
| `/stats` stall（`look_floor`） | 19 回 / 10.775s = 1.76 回/s、excess 1.355s = 12.6%、median 64ms / max 103ms |
| トピック Hz（idle） | `/arm_camera/image_raw` **3.02**（4×RTF~0.755）、`/scan` **3.87**、`/odom` 19.05、`/tf` 76.08（verifier の `look_floor` では `/arm_camera` 3.475） |
| auto_grasp パラメータ | `image_width=320, image_height=240`（実測） |
| sim_target_detector パラメータ | `min_area_px=45.0, overhead_roi_radius_px=90.0, detector_mode=vision`（実測、設計どおり） |
| 起動 | clean install 後初回 20.4s（helper/plan 再生成込み）、2 回目以降 7.11–7.65s、最終 7.34s（内部 5.4s） |
| メモリ / CPU（idle） | `gz sim -s` 171% 567MB、container 98.9%、used 2734MB / avail 5187MB / swap 561MB（旧 build の残り） |

- 旧 lite（640×360@6: RTF 0.53–0.65、stall 3.25/s、excess 41.8% wall、median 131ms、カメラ 4.12Hz）からの改善は **RTF +0.15 程度（0.56→0.71）**。stall 頻度はほぼ同じ 3.03/s だが 1 回の stall が約半分（median 131→52ms）、excess 41.8%→21.0% に減った（measured）。
- ただし **目標 ~0.9 と 640×360@2 の 0.82–0.889 には未達**（idle の `/stats` cum 0.760、verifier 再計測でも 0.842）。0.9 を狙うには 320×240 のまま rate 2–3 にするか更なる軽量化が必要（**320×240@2 は未実測**）。
- 実効カメラは **3.0–3.5 fps** で旧 lite 4.12 Hz より低下し、把持フレームレートは下がる。把持トリガは `No valid visual landmark localized yet.` で 48 秒 SEARCHING・picked なし、ベースライン（640×360 同条件）が無いため回帰と断定できない（**★要確認★**、§8）。
- verifier #40 がログから独立再解析し、idle の `/clock` 0.7114、`/stats` 0.760、stall 3.03/s、excess 21.0% を一致確認した（confirmed）。`/clock` 144.96Hz は 30 メッセージ短窓の不整合値であり RTF 推定に使わない（#40）。

## 4. 実測ボトルネック 2: GUI + RViz の浪費（measured）

| 条件 | 全 CPU | gz gui | rviz2 | メモリ | RTF | 出典 |
|---|---:|---:|---:|---|---:|---|
| GUI+RViz ON、arm=true、cam=6Hz | 691% | 144% | 111% | used 3.4–3.5GB / avail 4.4–4.5GB | 0.547 | #19, #22 |
| ヘッドレス、arm=true、cam=6Hz | 409% | 0 | 0 | used 2.6–2.8GB / avail 5.1–5.3GB | 0.576–0.647 | #19, #22 |

- GUI+RViz は **255%（8 コアの 32%）+ 約 0.8GB** を消費するが、RTF 効果は **+0.03–0.10 のみ**（0.547→0.576–0.647、measured）。CPU/メモリ/熱の純損失であり、RTF 改善の主レバーではない（#19, #22, #40）。
- 既定オフ化の実地確認（sim-ops #26、DISPLAY=:0 のまま `MEISTER_GUI`/`MEISTER_RVIZ` 未設定）: 起動 7.01 秒、`gz sim gui` 0 プロセス・`rviz2` 0 プロセス、idle RTF 20s **0.563**（旧ヘッドレス域と同等）。opt-in（`MEISTER_GUI=1 MEISTER_RVIZ=1`）では起動 8.42 秒、gz gui 132%・rviz2 105% が実在することを確認（measured）。
- 以前の「GUI 66% / RViz 34%」という記録は、2026-11-20 の **当時も llvmpipe の GL コンテキスト**での step 1ms・RTF≈0.2 条件下で GUI/RViz を切ったときの節約量であり、今回の絶対使用率（step 4ms）とは条件が異なる（confirmed: `5fd7f2d4:docs/bench/2026-11-20-cpu-analysis.md`、#31）。`docs/appendix/migrated-comment-knowledge.md:138` を条件付きの記述に訂正した。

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
| 修正後 lite 320×240@4 初回（clean install 後、helper 再コンパイル込み） | 20.4s | — | #39, #40 |
| 修正後 lite 320×240@4 2 回目以降 | 7.11–7.65s | — | #39, #40 |
| 修正後 lite 最終起動 | 7.34s | 5.4s | #39, #40 |

- 初回 23.1s のうち **~14.1s は `.meister_component_container` / `.meister_gz_fast_start.so` / launch plan の初回生成**。2 回目以降は plan キャッシュで 6–8 秒に短縮される（#8, #22, #26）。clean install 後の修正後初回も同種に 20.4s かかった（#39, #40）。
- 起動はボトルネックではない。plan キャッシュのキーは ECO/EXTRA 引数非空時に `LAUNCH_ARGS` の checksum を含むため、カメラ引数の変更で古い plan は再利用されない（#31 の launch 確認）。

## 6. ビルド A/B と revert（measured / confirmed）

`ecf478f4`（colcon fallback の per-package job budget: `WORKERS=4` で `jobs/pkg=2`、`-l` なし）を、main の従来方式（`-j8 -l8`）とクリーンビルドで比較した（sim-ops、sim 停止、同フラグ、`rm -rf ros/build ros/install`、loadavg 待機後、順序 new→old の単発）。数値は verifier #40 がログから再計算して確認した（confirmed）。

| 条件（2s サンプル） | wall | 平均 CPU | 最大 RSS | rc | running 平均/最大 | loadavg1 最大 | swap ピーク | avail 最小 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 旧（main、各 pkg `-j8 -l8`） | **536.26s**（8:56.25） | 455% | 2,278,064 KB | 0 | 8.25 / 26 | 18.74 | **838→4,914MB**（容量 4,984MB） | **61MB** |
| 新（`ecf478f4`、`jobs/pkg=2`、`-l` なし） | **573.60s**（9:33.58） | 298% | 2,279,508 KB | 0 | 4.27 / 13 | 6.89 | 833→846MB | 686MB |

パッケージ別時間（#39, #40）:

| パッケージ | 新 | 旧 |
|---|---:|---:|
| lidar | 47.1s | 3:09 |
| vision | 2:42 | 3:48 |
| serial_bridge | 2:59 | 4:56 |
| webnav | 4:15 | 5:27 |
| autonomy | **2:02** | **1:06** |
| moveit_config | **3:04** | **2:10** |

- **ccache（両者実質 cold）**: old は絶対パスの専用空ディレクトリで **0 hits / 119 misses** を確認（confirmed）。new は `CCACHE_DIR` を相対パス指定したため各パッケージの build cwd 基準にキャッシュが散在し（`ros/build/*/log/ccache_ab_new`）、root の `ccache -s` では `Local storage: 0.0` のみで hits/misses の内訳が取れない。ただしヒットは無く全 TU をコンパイルしており、**new に有利な warm cache は無い**（confirmed、#39, #40）。ccache レイアウトは完全同一ではなく、絶対パス指定が望ましい（手順の軽微な欠陥）。
- **並列度とメモリ**: new は `jobs/pkg=2` のため平均 running が 8.25→4.27 に低下し、wall は **+37.34 秒（約 7% 遅い）**。old は高並列（running 最大 26）で swap を 4.9GB まで使い、avail 最小 61MB・avail<500MB が 46/244 サンプル・major faults 2.41M のメモリスラッシュを起こしていたが、それでも速かった。新は並列フェーズが速い（例: lidar 189→47s）一方、直列尾部の autonomy（1:06→2:02）と moveit_config（2:10→3:04）が 2 jobs/pkg で悪化した。
- **解釈の訂正**: この A/B は `-l8` 除去**単独**の検証ではなく、`jobs/pkg=2` で並列度を下げた変更との合成である。言えるのは「new は並列度が下がり wall が約 7% 悪化、改善の証拠なし」まで（measured）。**依存 DAG の直列尾部**（webnav→autonomy→moveit_config、`package.xml` 依存と `.ninja_log` 解析）は #24 の静的解析からの**仮説**であり、`-l8` 除去単独の効果は未分離（**★要確認★**）。A/B の順序は new→old の単発で、開始時 load も新 1.79 / 旧 0.85 と異なり、メモリ・ページキャッシュ差も交絡している（#40）。
- **revert 判断**: 改善の証拠が無いため `ecf478f4` を `3c0502ee` で revert した（build は main と同一）。revert コミットメッセージには当時の「最適化の余地は DAG 直列尾部、-l8 除去は効果なし」という表現が残るが、本節の解釈を正とする（履歴 hash を維持するためメッセージは変更していない）。revert 判断自体は妥当（confirmed、#40）。
- 参考: sim-ops の 19:41 初回 old build は共有 warm ccache（60 hits）・swap 0 で 515.93s / 442% / 2.17GiB だった（#39, #40）。A/B の old は cold なので直接比較しない。
- A/B ログ: sim-ops worktree `log/build_ab_{old,new}{.log,_result.txt,_ccache.txt,_loadavg.txt}`、退避先 `/home/so/Meistar/log/swarm_baseline_20261229_sim-ops/camfix_20261230/`。

## 7. 修正内容

| 修正 | ファイル | コミット |
|---|---|---|
| software GL 時は GUI/RViz を既定オフ（明示 `MEISTER_GUI=1` / `MEISTER_RVIZ=1` で opt-in、hardware GL は不変） | `launch:460-468` | `b39d5786` |
| lite の arm_camera を **320×240 @ 4 Hz** に。`MEISTER_ARM_CAMERA_WIDTH/HEIGHT/RATE` の明示 env が最優先、full は 640×360@10 のまま | `launch:485-500,506` | `807c4c96` |
| arm_camera 引数を `mapping_nav → robot_state_publisher → xacro` に配線。URDF は `simulation.launch.py` ではなく robot_state_publisher が生成し、simulation は `/robot_description` を spawn するだけ（confirmed） | `mapping_nav.launch.py:60-96,165-186`、`robot_state_publisher.launch.py:20-32`、`virtual_arm.urdf.xacro:20-22,326-333` | `807c4c96` |
| auto_grasp の `image_width/height` を実描画解像度で上書き。K は width+hfov から `fx=fy`、`cx/cy` を導出するため一致 | `mapping_nav.launch.py:128-139`、`auto_grasp_mobile_sim.yaml:42-48` | `807c4c96` |
| sim_target_detector の `min_area_px` / `overhead_roi_radius_px` を width<640 でスケール（320×240 で 180→45 / 180→90、角度等価）。width>640 は C++ の `res_scale` に委譲（二重スケール防止） | `mapping_nav.launch.py:90-96` | `807c4c96`, `d70ddfd4` |
| 320×240 の 4:3 化（垂直 FoV 52.24°→66.35°）、絶対 px パラメータ（`align_pixel_tolerance_px=2.5`, `max_pixel_jump=75.0`、C++ 既定 1.5/35.0）・`self_mask_bottom_ratio=0.30` の角度換算変化を注記（★要確認★） | `auto_grasp_mobile_sim.yaml:45-48` | `807c4c96`, `5101e922` |
| docs: GL/GUI 既定訂正、CPU 数値の条件付き訂正、arm_camera env 追記 | `docs/commands.md:73-97`、`docs/perf/README.md`、`docs/appendix/migrated-comment-knowledge.md:138`、[2026-12-14 audit](2026-12-14-orangepi5max-bottleneck-audit.md) | `45612f93`, `74b0a57b`, `5101e922` |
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

- **320×240@4 は measured 化済み（§3.4）だが目標未達**: RTF 0.71–0.84（idle 標準姿勢 0.711 / `look_floor` 0.786–0.842）、目標 ~0.9 と 640×360@2 の 0.82–0.889 には未達。実効カメラ 3.0–3.5 fps。**320×240@2 は未実測**、full 既定（640×360@10）の動作も未実測（**✗ 未検証**）。`MEISTER_ARM_CAMERA_WIDTH/HEIGHT` の上書き実測も未実施（`MEISTER_ARM_CAMERA_RATE=2/6` の上書きは 320×240@2/@6 として実測済み）。
- **把持回帰**（320×240 の検出精度、IBVS 3 フレーム/1.2s、px 許容・self-mask の角度変化）: 把持トリガは `No valid visual landmark localized yet.` で 48 秒 SEARCHING・picked なしだった（#39, #40）。ベースライン（640×360 同条件）が無いため回帰と断定できないが、**★要確認★** のまま。このトリガ後に auto_grasp が `look_floor` 姿勢のままになり、RTF が idle 標準姿勢と変わった点に留意（姿勢・窓依存、§3.4）。
- **width>640 上書きの実挙動**: launch 側は width<640 のみ補正し C++ の `res_scale` に委譲する論理を static 確認したが、実起動での確認は未実施（**★要確認★**、#33）。
- **走行中の RTF 低下（0.461）の物理的原因**: 接触物理・arm 5 関節の寄与は未分離（**★要確認★**）。`grasp_arena.sdf:7` の `max_step_size=0.004` を 0.01 にする案は未検証（**✗ 未検証**）。
- **arm 物理 / 購読者の個別寄与**: arm=false はカメラ描画も止まるため分離できていない（**★要確認★**、#24）。
- **vision 20–30Hz / detection_node**: `with_yolo=false` かつ ONNX モデル未配置で未検証（**✗ 未検証**）。
- **build A/B の残る不確実性**: 新方式が約 7% 遅いことは measured（573.60s vs 536.26s）で revert 判断は妥当だが、この A/B は `jobs/pkg=2` による並列度低下との合成であり、**`-l8` 除去単独の効果と DAG 直列尾部の因果は未分離（★要確認★）**。A/B は new→old の単発で、ccache レイアウトとメモリ条件も非対称（#40）。
- **hardware GL の性能記録**: 2026-12-29 訂正で撤回済み。Panfrost GL 3.3 は描画破損・LiDAR 崩壊のため既定にしない（P13）。

## 9. 出典

- 作業ボード記録: #8（初回起動・基線）、#19（A/B 実測）、#21（起動時間まとめ）、#22（runtime-profile 集計）、#24（verifier 独立再解析・静的レビュー）、#26（GUI/RViz 既定 off/opt-in 実測、build A/B 条件）、#31（320×240 static review、F1/F2/F3）、#32（意図した挙動差の受理）、#33（F1/F3/docs 修正）、#39（2026-12-30 320×240@4 実測・build A/B 最終）、#40（verifier 最終検証・独立再計測）。
- 一次ソース: `launch`、`ros/src/umeonigiri_autonomy/launch/mapping_nav.launch.py`、`ros/src/umeonigiri_autonomy/launch/robot_state_publisher.launch.py`、`ros/src/umeonigiri_autonomy/launch/simulation.launch.py`、`ros/src/umeonigiri_description/urdf/virtual_arm.urdf.xacro`、`ros/src/umeonigiri_moveit_config/config/auto_grasp_mobile_sim.yaml`、`ros/src/umeonigiri_moveit_config/src/{sim_target_detector,auto_grasp_node}.cpp`、`ros/src/umeonigiri_moveit_config/include/umeonigiri_moveit_config/eye_in_hand_kinematics.hpp`、`ros/src/umeonigiri_autonomy/worlds/grasp_arena.sdf`、`docs/commands.md`、`docs/appendix/migrated-comment-knowledge.md`。
- 計測ログ: `/home/so/.dsh/swarm-workspaces/sessionfac0f/sim-ops-my8kt7ie-28ab9b/log/`（`launch_sim_swarm_*.log`、`camfix_rtf.txt`、`launch_sim_swarm_camfix_final.log`、`build_ab_{old,new}{.log,_result.txt,_ccache.txt,_loadavg.txt}`）、退避先 `/home/so/Meistar/log/swarm_baseline_20261229_sim-ops/`（`camfix_20261230/` を含む）、`/tmp/meister_prof/`、`/tmp/verifier_stats_final.txt`。
- ビルド A/B の出典: **旧** = main（`9a8273dc`）の `build`、**新** = `ecf478f4`。2026-12-29 20:19–20:39 JST、両者実質 cold（ccache レイアウトは非対称、#40）。320×240@4 の実測は 2026-12-30 10:33–10:44 JST（#39, #40）。
- 参考（履歴）: `5fd7f2d4:docs/bench/2026-11-20-cpu-analysis.md`（旧 GUI/RViz 66%/34% の条件）。
