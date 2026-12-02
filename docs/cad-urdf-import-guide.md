# Mechanical CAD to URDF/STL Integration Guide

## Registered Meshes (`umeonigiri_description/meshes/`)

Converted from the STEP files included in the mechanical team's archive (`1126_A0000_2026マイスター_全体.zip`):

| Mesh File | Source CAD | Units | Integration Status |
| :--- | :--- | :--- | :--- |
| `ld19.stl` | `LD19.step` | mm (`scale="0.001 0.001 0.001"`) | Active in `urdf/lidar.xacro` (`lidar_link` visual) |
| `as5600_magnetic_encoder.stl` | `AS5600_magnetic_encoder.step` | mm (`scale="0.001 0.001 0.001"`) | Registered in `meshes/` for steering encoder assemblies |

## Remaining SOLIDWORKS Assemblies (`.SLDASM` / `.SLDPRT`)

The remaining 117 `.SLDPRT` and 11 `.SLDASM` files (including `A0000_2026マイスター_全体.SLDASM` and `A0001_2026マイスター_アーム.SLDASM`) are stored in SOLIDWORKS's proprietary binary format and cannot be decoded by open-source Linux tools. To complete the chassis and arm mesh swap:

1. **In SOLIDWORKS (Windows)**, open `A0000_2026マイスター_全体.SLDASM` (chassis) and `A0001_2026マイスター_アーム.SLDASM` (arm).
2. Export either:
   - **Option A (Recommended)**: Use the `sw_urdf_exporter` add-in (`File -> Export as URDF`) to generate `.urdf` + binary `.stl` meshes per moving link.
   - **Option B**: Export each rigid link sub-assembly (`base_link`, `shoulder`, `upper_arm`, `wrist`, `finger_left`, `finger_right`) via `File -> Save As -> STEP AP214 (*.step)` or `STL (*.stl)` (Binary, millimeters).
3. Drop the exported `.stl` files into `ros/src/umeonigiri_description/meshes/` (installed automatically by `CMakeLists.txt`).

## URDF / MoveIt Swap Contract

Keep the following link and joint names unchanged when substituting mechanical meshes so MoveIt 2, `auto_grasp_node`, and `arm_gazebo_bridge` continue working without code changes:

- **Chassis**: `base_footprint` -> `base_link` -> `lidar_link` (`lidar_joint`)
- **3-DOF Arm (yaw, shoulder, wrist)**:
  - `virtual_arm_base_link` -> (`virtual_joint1`, Z-axis yaw) -> `virtual_arm_shoulder_link`
  - `virtual_arm_shoulder_link` -> (`virtual_joint2`, Y-axis pitch) -> `virtual_arm_upper_link`
  - `virtual_arm_upper_link` -> (`virtual_joint3`, Y-axis elbow pitch) -> `virtual_arm_forearm_link`
  - `virtual_arm_forearm_link` -> (`virtual_joint4`, Y-axis wrist pitch) -> `virtual_arm_wrist_link`
- **Gripper & Eye-in-Hand Camera**:
  - `virtual_arm_wrist_link` -> (`virtual_gripper_joint`, prismatic) -> `virtual_arm_tcp_link`
  - `virtual_arm_wrist_link` -> (`virtual_gripper_right_joint`, mimic prismatic) -> `virtual_arm_right_finger_link`
  - `virtual_arm_wrist_link` -> (`virtual_arm_pinch_center_joint`, fixed) -> `virtual_arm_pinch_center_link`
  - `virtual_arm_wrist_link` -> (`virtual_arm_camera_joint`, fixed) -> `virtual_arm_camera_link`
- After replacing arm link lengths (`z0`, `l1`, `l2`) or camera mount (`camera_wrist_xyz`, `camera_wrist_rpy`), update the matching parameters in `ros/src/umeonigiri_moveit_config/config/auto_grasp_sim.yaml` and `auto_grasp_real.yaml`.
