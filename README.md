# チームうめおにぎり　お掃除ロボット

ROS 2 Jazzy + Gazebo + ESP32 による自律移動・4自由度アーム把持ロボット（6輪ロッカーボギー / 4輪操舵）の制御ソフトウェア一式です。

## クイックスタート

```bash
# 1. ROS 2 全7パッケージのビルド（Release, symlink-install）
./build

# 2. シミュレーション起動（Gazebo + SLAM + Nav2 + 仮想アーム + Web UI :8088）
./launch --sim grasp_arena        # ワールド: grasp_arena | warehouse | maze | empty | stairs

# 3. 実機配線モード起動（LD-D500 + ESP32 + M5Stack IMU + SLAM/Nav2 + Web UI）
./launch

# 4. 仮想アーム自動把持の単体検証（Gazebo + MoveIt 2 + RViz + Vision）
./scripts/launch_arm_gasp.sh

# 5. Vision 単体起動
./scripts/launch_vision.sh

# 6. 全プロセス停止（対象 ROS_DOMAIN_ID のみ）
./kill.sh
```

詳細な起動オプション・テスト・ベンチ検証コマンドは [docs/commands.md](docs/commands.md) を参照してください。

## リポジトリ構成

| パス | 役割 |
|---|---|
| `ros/src/umeonigiri_description` | ロボット URDF/Xacro・STL メッシュ・Gazebo スポーン |
| `ros/src/umeonigiri_autonomy` | Nav2（`ShortestSmoothPlanner` / `ExactPathTracker`）・SLAM・起動 launch 群 |
| `ros/src/umeonigiri_moveit_config` | 4-DOF 仮想アーム MoveIt 2 設定・`auto_grasp_node` / `arm_gazebo_bridge` |
| `ros/src/umeonigiri_vision` | YOLOv8 / RKNN NPU / ONNX 物体検出・FastSAM・ハンドランドマーク（[README](ros/src/umeonigiri_vision/README.md)） |
| `ros/src/umeonigiri_webnav` | 運行コンソール Web UI（HTTP + MJPEG, `:8088`） |
| `ros/src/umeonigiri_serial_bridge` | PC ⇄ ESP32 バイナリ通信・6W4WS キネマティクス・オドメトリ・FOC/IMU ブリッジ |
| `ros/src/umeonigiri_lidar` | LD-D500 2D LiDAR ドライバ・3D チルト補正（[README](ros/src/umeonigiri_lidar/README.md)） |
| `firmware/main_board` | メイン制御 ESP32（ステアリング / アーム / グリッパー / `0xA5` バイナリ通信, [README](firmware/main_board/README.md)） |
| `firmware/foc_rover` | MKS ESP32 FOC V2.0 駆動ファーム（LA8308 90KV @ 12V, 3軸×2ch, [README](firmware/foc_rover/README.md)） |
| `firmware/foc_sensorless` | センサレス FOC（I/f + MXLEMMING Observer + 出力軸 AS5600, [README](firmware/foc_sensorless/README.md)） |
| `firmware/m5stack_imu` | M5Stack Tab5 BMI270 IMU 送信ファーム（[README](firmware/m5stack_imu/README.md)） |
| `firmware/pwm_servo_adjust` | PWM サーボ単体ベンチファーム（[README](firmware/pwm_servo_adjust/README.md)） |
| `android/meister-vision` | Android 補助アプリ `MeisterVision`（[README](android/meister-vision/README.md)） |
| `android/meister-skeleton` | MediaPipe 手指骨格検出プロトタイプ Android アプリ |
| `scripts/` | 起動スクリプト（`launch_arm_gasp.sh`, `launch_vision.sh`, `rviz_remote.sh`, `pwm_servo`）・ビルド/設定生成ヘルパ |
| `tools/` | 設定生成（`gen_config.py`）・URDF 検証・RKNN / FastSAM / Grasp / 音声指令プロトタイプ |

## ドキュメント一覧

| ドキュメント | 内容 |
|---|---|
| [AGENTS.md](AGENTS.md) | 開発ルール・ワークツリー運用（R13）・検証基準のインデックス |
| [docs/DESIGN.md](docs/DESIGN.md) | Web UI 運行コンソールのデザイン仕様 |
| [docs/PRODUCT.md](docs/PRODUCT.md) | 運行コンソールのプロダクト定義（DESIGN.md と対になる） |
| [docs/architecture.md](docs/architecture.md) | システム全体構成・レイヤ依存方向・通信周期・設計規約 |
| [docs/code-map.md](docs/code-map.md) | ファイル単位の責務マップ |
| [docs/commands.md](docs/commands.md) | ビルド・テスト・起動・プロファイリングコマンド集 |
| [docs/coding-standards.md](docs/coding-standards.md) | 命名規則・禁止事項・コメント規約・テスト配置 |
| [docs/pitfalls.md](docs/pitfalls.md) | 開発で踏んだ罠とプロジェクト固有の制約 |
| [docs/moveit-setup.md](docs/moveit-setup.md) | MoveIt 2・仮想アーム構成と検証記録 |
| [docs/cad-urdf-import-guide.md](docs/cad-urdf-import-guide.md) | STEP CAD → URDF / STL インポート手順 |
| [docs/datasheets/README.md](docs/datasheets/README.md) | 部品データシート一次情報（LA8308 / STS3235 / STS3215）とコード照合結果 |
| [docs/perf/README.md](docs/perf/README.md) | 性能・精度ベンチマーク記録インデックス（Orange Pi 5 Max / Gazebo） |
| [docs/superpowers/README.md](docs/superpowers/README.md) | 個別機能の設計書（specs）および実装計画（plans） |
| [docs/migrated-comment-knowledge.md](docs/migrated-comment-knowledge.md) | コードコメントから移行した設計知見 |

### ツール・サブプロジェクト README

- [tools/fastsam/README.md](tools/fastsam/README.md) — FastSAM-s / x の RK3588 NPU 実測手順
- [tools/grasp/README.md](tools/grasp/README.md) — 把持候補の可視化（YOLOv8n / NPU）
- [tools/rknn/README.md](tools/rknn/README.md) — YOLOv8 モデルの RKNN 変換手順
- [tools/voice_cmd_proto/README.md](tools/voice_cmd_proto/README.md) — オフライン Whisper 音声指令プロトタイプ
