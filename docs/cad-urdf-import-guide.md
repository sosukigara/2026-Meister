# Mechanical CAD to URDF/STL Integration Guide

## Verified CAD Dimensions (`A0000_2026マイスター_全体.STEP`)

All URDF geometry, meshes, navigation footprints, and 6W/4WS + 4-DOF arm kinematics are derived directly from `A0000_2026マイスター_全体.STEP` (Y-up SOLIDWORKS assembly transformed to ROS REP-103: `x = +Z_cad`, `y = +X_cad`, `z = +Y_cad`, origin at ground contact plane `Y_cad = -392.72 mm`, lateral center `X_cad = -134.00 mm`, front-rear axle midpoint `Z_cad = -103.29 mm`):

| Parameter | CAD Value | Notes |
| :--- | :--- | :--- |
| Wheel outer diameter | **180.0 mm** (`R = 0.090 m`) | `P0038_EPDM_T10` rubber tire (35 mm wide) over 160 mm hub `P0064` |
| Wheelbase (front-to-rear) | **607.5 mm** (`0.6075 m`) | FL/FR `x = +0.3037`, ML/MR `x = -0.0004`, RL/RR `x = -0.3037 m` |
| Track width (center-to-center) | **342.5 mm** (`0.3425 m`) | Left `y = +0.1713 m`, Right `y = -0.1713 m` |
| Overall footprint (L × W) | **787.5 × 447.1 mm** | Nav2 footprint `±0.394 × ±0.224 m`, circumscribed `R = 0.453 m` |
| `base_footprint` → `base_link` | `z = 0.3026 m` | Rocker main axle (`P0048`) height above ground |
| LiDAR (`LD19`) emitter plane | `(-0.0577, 0.0, 0.4173) m` | `lidar_joint` = `(-0.0577, 0.0, 0.1147)` from `base_link` |
| Onboard trash bin (`P0058`) | `x ∈ [-0.211, -0.091], y ∈ [-0.107, 0.107], z ∈ [0.343, 0.421] m` | Rear-top mounted (`120 × 214 × 78 mm`) |
| Arm base mount (`virtual_arm_base_link`) | `(0.0419, 0.0, 0.2481) m` | `chassis_to_arm_base` = `(0.0419, 0.0, -0.0545)` from `base_link` |
| Arm link lengths (`z0, l1, l2, l3`) | `0.1310, 0.2860, 0.2805, 0.1172 m` | `J1 = 0.0469 m`, `J2 = 0.0841 m` (shoulder), `l1` P1001, `l2` P1010, `l3` gripper TCP |

## Registered Meshes (`umeonigiri_description/meshes/`)

All meshes below are binary STLs pre-transformed into ROS REP-103 meters and zero-pose aligned (arm links stand along `+Z` at `q = [0,0,0,0]`):

| Mesh File | URDF Link | Source CAD Components |
| :--- | :--- | :--- |
| `chassis_body.stl` | `base_link` | Main frame, body panels, trash bin `P0058`, monitor `P0072` (segmented from `chassis.stl`) |
| `rocker_left.stl` / `rocker_right.stl` | `rocker_{left,right}_link` | Left/right rocker arms pivoting at main rocker shaft `(0, ±0.1713, 0)` in `base_link` |
| `bogie_left.stl` / `bogie_right.stl` | `bogie_{left,right}_link` | Left/right bogie beams pivoting at `(-0.1520, ±0.1713, -0.0500)` (`hb = 162.6 mm`) |
| `wheel.stl` | `wheel_{fl,fr,ml,mr,rl,rr}_link` | `P0064_3dp_pla_車輪ブラシレス用` + `P0038_EPDM_T10` (180 mm OD) |
| `ld19_cad.stl` | `lidar_link` | `LD19` assembly centered at `LD19_EMITTER_1` optical plane |
| `arm_base.stl` | `virtual_arm_base_link` | `A0005_マイスター_アーム_方位拡張性` yaw base & belt drive |
| `arm_shoulder.stl` | `virtual_arm_shoulder_link` | `P1027`, `P1022_RDS5160`, `P1028`, `SSCMW10_1` |
| `arm_upper.stl` | `virtual_arm_upper_link` | `P1002`, `P1001_CFRP_丸パイプ_1`, `P1006/P1008`, elbow `STS3215` |
| `arm_forearm.stl` | `virtual_arm_forearm_link` | `P1009`, `P1010_CFRP_丸パイプ_2`, wrist `STS3215` |
| `arm_wrist.stl` | `virtual_arm_wrist_link` | `P1014`, `P1015`, `P1020`, `P1016/P1017` gears, gripper `STS3215` |
| `arm_finger_left.stl` / `arm_finger_right.stl` | `virtual_arm_tcp_link` / `virtual_arm_right_finger_link` | `P1029_3DP_PETCF_ハンドサーボ側` jaws |

## URDF / MoveIt Swap Contract

All original link and joint names are preserved so MoveIt 2, `auto_grasp_node`, and `arm_gazebo_bridge` work without code changes:

- **Chassis**: `base_footprint` -> `base_link` -> `lidar_link` (`lidar_joint`)
- **4-DOF Arm (yaw, shoulder, elbow, wrist)**:
  - `virtual_arm_base_link` -> (`virtual_joint1`, Z-axis yaw) -> `virtual_arm_shoulder_link`
  - `virtual_arm_shoulder_link` -> (`virtual_joint2`, Y-axis pitch) -> `virtual_arm_upper_link`
  - `virtual_arm_upper_link` -> (`virtual_joint3`, Y-axis elbow pitch) -> `virtual_arm_forearm_link`
  - `virtual_arm_forearm_link` -> (`virtual_joint4`, Y-axis wrist pitch) -> `virtual_arm_wrist_link`
- **Gripper & Eye-in-Hand Camera**:
  - `virtual_arm_wrist_link` -> (`virtual_gripper_joint`, prismatic) -> `virtual_arm_tcp_link`
  - `virtual_arm_wrist_link` -> (`virtual_gripper_right_joint`, mimic prismatic) -> `virtual_arm_right_finger_link`
  - `virtual_arm_wrist_link` -> (`virtual_arm_pinch_center_joint`, fixed) -> `virtual_arm_pinch_center_link`
  - `virtual_arm_wrist_link` -> (`virtual_arm_camera_joint`, fixed) -> `virtual_arm_camera_link`
