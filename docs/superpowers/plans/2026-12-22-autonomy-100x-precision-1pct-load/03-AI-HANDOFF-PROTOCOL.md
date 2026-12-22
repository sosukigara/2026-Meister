# 他 AI エージェント向け 実行ハンドオフ・プロトコル

> **親計画書**: [00-MASTER-PLAN.md](00-MASTER-PLAN.md)
> **目的**: この計画書を受け取った別 AI（Claude Code / Codex / OpenCode / Antigravity 等）が、ルール違反・手戻り・未検証クローズを起こさず、最小トークンで確実に実装・計測・マージまで完走するための実行仕様。

---

## 1. 着手前チェックリスト（最初に必ず読むこと）

1. [AGENTS.md](../../../../AGENTS.md) 全文（特に §4 Absolute Rules R1–R13、§4.1 Worktree Workflow、§7 Verdict Vocabulary）。
2. [docs/pitfalls.md](../../../pitfalls.md)（特に P13 ソフトウェア GL 必須・`top` 禁止・`/scan` 0.092–0.130 m 固定異常、P19 `sensor_profile:=lite`）。
3. [ros/config/meister_robot.yaml](../../../../ros/config/meister_robot.yaml)（物理定数の唯一の出所。変更時は `python3 tools/gen_config.py` 必須）。
4. 計画書 3 本（`00-MASTER-PLAN.md`, `01-PRECISION-100X.md`, `02-LOAD-1PCT.md`）。

---

## 2. 絶対厳守事項（NG リスト）

- **R13（Worktree 強制）**: `/home/so/Meister`（`main` チェックアウト）で直接ファイルを編集・ビルド・コミットしてはならない。必ず `.worktrees/<topic>` を切って作業し、`main` へ `--no-ff` マージした後にのみ `main` から `git push origin main` する。
- **R1（ファイルサイズ）**: 新規・分割後ファイルは 1 ファイル 1 責務、**300 行以内**（最大でも 350 行）を厳守。
- **R2（単一定義源）**: `0.6075`, `0.3425`, `0.180` 等の車体寸法を C++ ソースへ直書き禁止。`TrackerConfig` / `OdometryConfig` / ROS パラメータ / `meister_robot.yaml` 経由で注入する。
- **R4 / R10（未実測値の捏造禁止）**:
  - 実機計測していない値を「改善済み」「問題なし」と書いてはならない。
  - 必ず以下の 4 語彙のみを使う：**Confirmed from a primary source** / **Measured** / **Needs confirmation (`★要確認★`)** / **✗ Unverified**。
- **計測前最適化の禁止**: Phase 0 のベースライン JSON（`docs/perf/logs/baseline_e52b468_*.json`）を取得・保存する前に、パラメータ変更やコード最適化に着手してはならない。
- **破壊的変更の禁止**: 既存の 12 gtest スイート（`umeonigiri_serial_bridge`）・`umeonigiri_autonomy`・`umeonigiri_lidar`・`umeonigiri_webnav` テストと、`launch` スクリプトの既存引数の後方互換性を壊さないこと。

---

## 3. 推奨 Worktree スライス & 実行順序（R12 準拠）

巨大な 1 コミットにまとめず、以下の **6 つの独立スライス** に分けて順次（または並列可能スライスは独立 worktree で）実装・計測・マージする。

| 順序 | Worktree / ブランチ名 | 対応タスク | 完了定義（DoD） |
| :---: | :--- | :--- | :--- |
| **1** | `feat/autonomy-bench-v2` | **Phase 0** (`P0.1–P0.2`) | `bench_autonomy_hotpaths`, `bench_scan_processor`, `profile_autonomy_stack.py` 追加。`baseline_e52b468_*.json` 取得・記録。`ci_quality_gate.sh --fast` PASS |
| **2** | `feat/autonomy-load-hotpaths` | **Track L2 + L3 + L4.2** | `EvaluateForwardClearance` 1/100 化（`forward_clearance_checker` 分離）、`d500_node` Cartesian 統合 + LUT、購読者 0 スキップ。マイクロベンチで目標 µs & 確保 0 回を実測 |
| **3** | `feat/autonomy-r1-split-odom` | **Track P1 + P2 + P3.1 + P4.1** | 巨大ファイル R1 分割、`half_l` R2 修正、6W4WS 実舵角 WLS オドメトリ・異方性共分散・診断フラグ、LiDAR 連続時系列 Deskew LUT。全 gtest 追加＆100% PASS |
| **4** | `feat/autonomy-precision-ctrl` | **Track P3.2 + P4.2–P4.4 + P5** | 解析曲率伝達（適応サンプリング＋Intra-Process）、ステア動特性 Smith 予測、`/esp32/steer_angles` 整定ゲート、双方向マイクロ終端収束、3 段階動的回避、`inf_is_valid: true`、BT XML 重複解消。`S1–S3` 精度 KPI 全 PASS |
| **5** | `feat/autonomy-load-arch` | **Track L1 + L4.1 + L5** | `real_robot.launch.py` 3 コンテナ分割（A76 RT / A55 I/O / A55 Aux）、`behavior_server` Jazzy コンポーネント実体確認、`velocity_smoother` バイパスモード、Costmap/SLAM/AMCL 桁削減＋Idle Gating。`S1–S4` で精度無劣化＋CPU 大幅削減を同時実測 |
| **6** | `docs/autonomy-100x-perf-report` | **Phase 3 記録** | Before (`e52b468`) vs After の実測比較表を `docs/perf/2026-12-XX-autonomy-100x-1pct-load.md` に記録し、`docs/perf/README.md` を更新 |

> **並列実行ヒント**: スライス 2 と 3 は編集ファイルが一部重なる（`exact_path_tracker_plugin.cpp`, `d500_node.cpp`）ため、コンフリクト回避のため **1 → 2 → 3 → 4 → 5 → 6 の直列**、または「`umeonigiri_serial_bridge`（P1）」「`umeonigiri_lidar`（P2+L3）」「`umeonigiri_autonomy`（L2+P3+P4）」の**パッケージ単位 3 並列**で進めると手戻りが最小になる。

---

## 4. 標準実行コマンド（各スライス共通の必須ゲート）

```bash
# 0. Worktree 作成（必ず /home/so/Meister から）
cd /home/so/Meister
git fetch origin
git worktree add -b <type>/<topic> .worktrees/<topic> origin/main
cd /home/so/Meister/.worktrees/<topic>

# 1. ROS 2 ビルド（Release で実性能を計測すること）
cd /home/so/Meister/.worktrees/<topic>/ros
colcon build --packages-select umeonigiri_autonomy umeonigiri_serial_bridge umeonigiri_lidar umeonigiri_webnav \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# 2. 単体テスト（100% PASS 必須）
colcon test --packages-select umeonigiri_autonomy umeonigiri_serial_bridge umeonigiri_lidar umeonigiri_webnav
colcon test-result --verbose

# 3. C++ マイクロベンチマーク（ホットパス時間 & 動的確保検証）
./build/umeonigiri_autonomy/bench_autonomy_hotpaths --json ../docs/perf/logs/bench_hotpaths_after.json
./build/umeonigiri_lidar/bench_scan_processor --json ../docs/perf/logs/bench_lidar_after.json

# 4. ヘッドレス自律走行ベンチマーク（S1–S4 全シナリオ + /proc CPU プロファイル）
cd /home/so/Meister/.worktrees/<topic>
./tools/run_autonomy_bench.sh --all --out docs/perf/logs/after_autonomy.json

# 5. 設定単一性・CI ゲート
python3 tools/gen_config.py --check
./tools/ci_quality_gate.sh --fast

# 6. 差分レビュー (R6) → コミット → main マージ → push → 後片付け
git diff main...HEAD --stat
git commit -m "<type>(<scope>): <concise summary>"
cd /home/so/Meister
git merge --no-ff <type>/<topic>
git push origin main
git worktree remove .worktrees/<topic>
git branch -d <type>/<topic>
```

---

## 5. 実機検証ゲート（Orange Pi 5 Max + 実機ロボット：`★要確認★` 一覧）

シミュレーションで全 KPI に合格しても、以下の項目は実機計測が完了するまで **`★要確認★`（Needs confirmation）** のまま隔離し、完了報告で「実機確認済み」と偽ってはならない。

- [ ] **H1（RK3588 実機負荷計測）**: Orange Pi 5 Max 上で `nav_rt_container` (CPU 4–6) / `io_bridge_container` (CPU 0–2) / `aux_ui_container` (CPU 3) + Vision (CPU 7 + NPU) のスレッド別 CPU 使用率・非自発的コンテキストスイッチ・待機時 CPU `< 1.0%` を `profile_autonomy_stack.py` で実測。
- [ ] **H2（`behavior_server` Composable 実体）**: ROS 2 Jazzy 実環境で `ros2 component types | grep -i behavior` を実行し、`real_robot.launch.py:394` の挙動を一次確認。
- [ ] **H3（STS3235 実負荷ステア動特性）**: 3S LiPo 実負荷下（接地状態）で 0°→30° ステップ応答を計測し、`max_steer_rate_rad_s`（暫定 `2.2 rad/s`）と 1 次遅れ時定数 `steer_time_constant_s`（暫定 `0.04 s`）および `steer_align_tolerance_rad` を確定。
- [ ] **H4（M5Stack Tab5 IMU Yaw 符号）**: 反時計回り（CCW = +Z）90° 回転で `/imu/data` の Yaw が `+1.57 rad` 増加することを実測（`serial_io.hpp:74` の `TODO(verify)` 解消）。
- [ ] **H5（LD-D500 UART 遅延 `serial_latency_ms`）**: 実機での静止→急旋回スキャン壁ズレを最小化する `serial_latency_ms`（暫定 `3.0 ms`）を校正。
- [ ] **H6（6W AS5600 + BMI270 実機オドメトリ）**: `drive_profile:=foc_production` で 5 m 直進＋90° 旋回の実測ドリフト `<= 0.30 %` と、1 輪浮き/空転時の WLS 異常輪除外を確認。
- [ ] **H7（実機ゴール停止精度）**: D500 ノイズ下での双方向マイクロ終端収束でハンチング・FOC 過電流ゼロ、停止誤差 `<= 3.0 mm / 5.0 mrad` を実測。

---

## 6. 各スライス完了時の報告テンプレート（他 AI 必須出力）

実装担当 AI は、各スライス完了時に以下を**数値とコマンド出力付き**で報告すること：

1. **変更コミット & 変更ファイル一覧**（全ファイルの行数 ≤ 300–350 行を確認）
2. **Before / After 定量比較表**（`bench_autonomy_hotpaths`, `bench_scan_processor`, `run_autonomy_bench.sh`, `profile_autonomy_stack.py` の実測値と倍率）
3. **テスト結果**（`colcon test-result --verbose` の PASS/FAIL 件数、`ci_quality_gate.sh --fast` の結果）
4. **R10 ステータス分類**:
   - Confirmed from primary source: ...
   - Measured: ...
   - Needs confirmation (`★要確認★`): ...
   - ✗ Unverified: ...
