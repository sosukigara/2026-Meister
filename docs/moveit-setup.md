# MoveIt 2 導入と仮想アーム設定（検証記録）

記録日: 2026-11-29（Asia/Tokyo）
作業ブランチ: `docs/moveit-setup`（worktree `.worktrees/moveit-setup`、起点 `origin/main`）

## 目的と範囲

ROS 2 Jazzy に MoveIt 2 を導入し、**実機に依存しない仮想アーム**で Motion Planning と
コントローラ実行まで動かすことを確認した。

- 対象: 仮想アーム（合成モデル）／`mock_components::GenericSystem`
- 対象外: 実機アーム、Gazebo ワールドとの接続、把持（G2）、comm_check

## 導入したパッケージ（実測）

```
ros-jazzy-moveit                        2.12.4-1noble.20261106.125230  install ok installed
ros-jazzy-moveit-core                   2.12.4-1noble.20261106.060446  install ok installed
ros-jazzy-moveit-ros                    2.12.4-1noble.20261106.112247  install ok installed
ros-jazzy-moveit-py                     2.12.4-1noble.20261106.105608  install ok installed
ros-jazzy-moveit-setup-assistant        2.12.4-1noble.20261106.123741  install ok installed
ros-jazzy-moveit-resources              3.1.0-1noble.20261106.054707   install ok installed
ros-jazzy-joint-trajectory-controller   4.43.1-1noble.20261106.024440  install ok installed
```

導入コマンド:

```bash
sudo DEBIAN_FRONTEND=noninteractive apt install -y \
  ros-jazzy-moveit ros-jazzy-moveit-setup-assistant \
  ros-jazzy-moveit-resources ros-jazzy-moveit-py \
  ros-jazzy-joint-trajectory-controller
```

`mock_components` は `hardware_interface`、`KDLKinematicsPlugin` は `moveit_kinematics` に
登録済みで、追加パッケージは不要だった（確認済み）。

## 構成

| ファイル | 役割 |
|---|---|
| `ros/src/umeonigiri_description/urdf/virtual_arm.urdf.xacro` | 可動 4 軸 + グリッパ 1 軸の仮想アーム。ros2_control の mock hardware を含む |
| `ros/src/umeonigiri_moveit_config/config/virtual_arm.srdf` | `virtual_arm` / `gripper` グループ、`home` / `target` 状態 |
| `.../config/kinematics.yaml` | KDL IK |
| `.../config/joint_limits.yaml` | 速度・加速度（位置リミットは URDF が唯一の定義元、R2） |
| `.../config/ompl_planning.yaml` | OMPL パイプライン、RRTConnect / RRT |
| `.../config/ros2_controllers.yaml` | JTC（アーム）と GripperActionController |
| `.../config/moveit_controllers.yaml` | MoveIt 簡易コントローラマネージャ |
| `.../config/moveit.rviz` | MotionPlanning プラグイン付き RViz 設定 |
| `.../launch/demo.launch.py` | move_group + robot_state_publisher + ros2_control + spawner + RViz |
| `.../scripts/planning_smoke.py` | `/move_action` への実リクエストと `/joint_states` 照合 |

### 仮想値について（R4）

アームのリンク長・関節可動域・速度はすべて**合成値**であり、実機の測定値ではない。
実機アームの寸法・可動域・関節フィードバックは ★要確認★ のまま。
この設定を実機へ流用してはならない。自己衝突判定も合成形状のため無効化している。

## ビルド

この環境では CMake が `/home/so/.local/bin/python3.13`（`catkin_pkg` なし）を選ぶため、
システム Python を明示する必要があった。

```bash
cd <worktree>/ros
source /opt/ros/jazzy/setup.bash
colcon build --packages-select umeonigiri_description umeonigiri_moveit_config \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 起動と操作

```bash
source /opt/ros/jazzy/setup.bash && source <worktree>/ros/install/setup.bash
ros2 launch umeonigiri_moveit_config demo.launch.py use_rviz:=true
```

RViz の MotionPlanning パネルで `Planning Group: virtual_arm`、`home` → `target` を選び
Plan & Execute で動く。ヘッドレス検証では `use_rviz:=false` を使用した。

## URDF 差し替え契約

実機移行時に変更するのは **URDF ファイルだけ**で済むように、MoveIt 側の設定は名前の契約に
依存させている。差し替え URDF は次の名前をそのまま使うこと。

| 種類 | 名前 |
|---|---|
| 関節 | `virtual_joint1`〜`virtual_joint4`、`virtual_gripper_joint` |
| リンク | `virtual_arm_base_link`、`virtual_arm_shoulder_link`、`virtual_arm_upper_link`、`virtual_arm_forearm_link`、`virtual_arm_wrist_link`、`virtual_arm_tcp_link` |
| グループ | `virtual_arm`（ベース→手首の chain）、`gripper`（グリッパ joint + tcp link） |
| ルートリンク | `virtual_arm_base_link`（SRDF の fixed virtual_joint の child） |

差し替え手順:

```bash
# 実機 URDF を umeonigiri_description/urdf/ に置き、
# ルートリンク名が上の表と違う場合だけ base_link を指定する。
ros2 launch umeonigiri_moveit_config demo.launch.py \
  urdf_file:=<実機 URDF のファイル名> \
  base_link:=<実機 URDF のルートリンク名>
```

SRDF / kinematics / controller / OMPL / RViz 設定は変更不要。寸法・可動域・速度上限だけを
実測値へ更新すればよい（その場合 URDF と `joint_limits.yaml` の両方を直すこと、R2）。

## 検証結果（実測）

1. URDF: `xacro virtual_arm.urdf.xacro` → 7,320 bytes、`check_urdf` が 6 リンクの連鎖を表示。SRDF も XML 解析 OK。
2. 起動: `/move_group`、`/robot_state_publisher`、`/controller_manager`、`/virtual_arm_controller`、
   `/virtual_gripper_controller` が node list に存在。アクションは
   `/move_action`、`/execute_trajectory`、`/virtual_arm_controller/follow_joint_trajectory`、
   `/virtual_gripper_controller/gripper_cmd`。
3. プランニング＋実行: `planning_smoke.py` の出力は
   `PLAN_OK points=13 duration=1.000s` / `EXECUTE_OK joint_states match target`。
   `/joint_states` が target（0.4, -0.5, 0.6, 0.2）に一致することを実測で確認。
4. RViz: 設定ファイルを `-d` で読み込んで 12 秒起動、エラー出力なし（手動終了）。
5. 最終起動ログで `Cannot infer URDF/SRDF`、`Could not find the planner configuration`、`ERROR` は 0 件。
6. URDF 差し替え検証: `urdf_file:=/tmp/virtual_arm_swap.urdf.xacro`（同一内容を別ファイル名で配置）で起動し、
   `/move_group` 等と `/move_action` が見え、`PLAN_OK points=12` / `EXECUTE_OK joint_states match target` を確認。
   SRDF / controller / OMPL / RViz 設定は無変更。

### 残る既知の警告（成功を妨げない）

- `controller_manager`: FIFO RT スケジューリング不可（権限不足）。周期オーバラン警告が初回に出る。
- `occupancy_map_monitor`: 3D センサプラグイン未定義（点群を使わないため未設定）。
- `position_controllers/GripperActionController` は非推奨（`parallel_gripper_controllers` は未導入）。

## 未実施 / 次のステップ

- Gazebo 内の実ロボット URDF へのアーム接続（今回は mock hardware のみ）。
- 実機アームの寸法・関節リミット・joint state の確定（★要確認★）後に実機向け MoveIt 設定を検討。
- グリッパの把持動作と G2 の実装。
- 実機 `comm_check` 3 手順 PASS を確認するまで commit しない（AGENTS.md §3）。
  現時点では未実施のため **commit / merge / push は行っていない**。
