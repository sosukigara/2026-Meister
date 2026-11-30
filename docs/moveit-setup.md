# MoveIt 2 Setup and Virtual Arm Configuration (Verification Record)

Recorded: 2026-11-29 (Asia/Tokyo)
Working branch: `docs/moveit-setup` (worktree `.worktrees/moveit-setup`, based on `origin/main`)

## Purpose and Scope

Installed MoveIt 2 on ROS 2 Jazzy and verified motion planning through controller execution using a **hardware-independent virtual arm**.

- In scope: Virtual arm (synthetic model) / `mock_components::GenericSystem`
- Out of scope: Physical arm, Gazebo world integration, grasping (G2), `comm_check`

## Installed Packages (Measured)

```
ros-jazzy-moveit                        2.12.4-1noble.20261106.125230  install ok installed
ros-jazzy-moveit-core                   2.12.4-1noble.20261106.060446  install ok installed
ros-jazzy-moveit-ros                    2.12.4-1noble.20261106.112247  install ok installed
ros-jazzy-moveit-py                     2.12.4-1noble.20261106.105608  install ok installed
ros-jazzy-moveit-setup-assistant        2.12.4-1noble.20261106.123741  install ok installed
ros-jazzy-moveit-resources              3.1.0-1noble.20261106.054707   install ok installed
ros-jazzy-joint-trajectory-controller   4.43.1-1noble.20261106.024440  install ok installed
```

Install command:

```bash
sudo DEBIAN_FRONTEND=noninteractive apt install -y \
  ros-jazzy-moveit ros-jazzy-moveit-setup-assistant \
  ros-jazzy-moveit-resources ros-jazzy-moveit-py \
  ros-jazzy-joint-trajectory-controller
```

`mock_components` is already registered in `hardware_interface`, and `KDLKinematicsPlugin` in `moveit_kinematics`; no additional packages were required (verified).

## Structure

| File | Role |
|---|---|
| `ros/src/umeonigiri_description/urdf/virtual_arm.urdf.xacro` | 4-DOF arm + 1-DOF gripper virtual arm; includes `ros2_control` mock hardware |
| `ros/src/umeonigiri_moveit_config/config/virtual_arm.srdf` | `virtual_arm` / `gripper` groups, `home` / `target` states |
| `.../config/kinematics.yaml` | KDL IK |
| `.../config/joint_limits.yaml` | Velocity/acceleration limits (URDF is the single source of truth for position limits, R2) |
| `.../config/ompl_planning.yaml` | OMPL pipeline, RRTConnect / RRT |
| `.../config/ros2_controllers.yaml` | JTC (arm) and `GripperActionController` |
| `.../config/moveit_controllers.yaml` | MoveIt simple controller manager |
| `.../config/moveit.rviz` | RViz config with MotionPlanning plugin |
| `.../launch/demo.launch.py` | `move_group` + `robot_state_publisher` + `ros2_control` + spawner + RViz |
| `.../scripts/planning_smoke.py` | Sends a real request to `/move_action` and checks `/joint_states` (removed in the C++ port — ✗ unverified replacement) |

### About Virtual Values (R4)

All arm link lengths, joint limits, and velocities are **synthetic values**, not physical measurements. Physical arm dimensions, ranges of motion, and joint feedback remain `[NEEDS VERIFICATION]`. Do not reuse this configuration directly on physical hardware. Self-collision checking is also disabled due to synthetic geometry.

## Build

On this machine, CMake picks `/home/so/.local/bin/python3.13` (which lacks `catkin_pkg`), so the system Python executable must be passed explicitly.

```bash
cd <worktree>/ros
source /opt/ros/jazzy/setup.bash
colcon build --packages-select umeonigiri_description umeonigiri_moveit_config \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## Launch and Operation

```bash
source /opt/ros/jazzy/setup.bash && source <worktree>/ros/install/setup.bash
ros2 launch umeonigiri_moveit_config demo.launch.py use_rviz:=true
```

In RViz's MotionPlanning panel, select `Planning Group: virtual_arm`, `home` → `target`, and click Plan & Execute. Headless verification used `use_rviz:=false`.

## URDF Swap Contract

To ensure only the **URDF file** needs changing when migrating to physical hardware, MoveIt config relies on the following naming contract. Replacement URDFs must preserve these names:

| Kind | Names |
|---|---|
| Joints | `virtual_joint1`–`virtual_joint4`, `virtual_gripper_joint` |
| Links | `virtual_arm_base_link`, `virtual_arm_shoulder_link`, `virtual_arm_upper_link`, `virtual_arm_forearm_link`, `virtual_arm_wrist_link`, `virtual_arm_tcp_link` |
| Groups | `virtual_arm` (base → wrist chain), `gripper` (gripper joint + tcp link) |
| Root link | `virtual_arm_base_link` (child of the SRDF fixed `virtual_joint`) |

Swap procedure:

```bash
# Place the physical arm URDF in umeonigiri_description/urdf/ and specify
# base_link only if the root link name differs from the table above.
ros2 launch umeonigiri_moveit_config demo.launch.py \
  urdf_file:=<physical_arm_URDF_filename> \
  base_link:=<physical_arm_root_link_name>
```

SRDF, kinematics, controller, OMPL, and RViz configs require no changes. Only measured dimensions, joint limits, and velocity caps need updating (update both URDF and `joint_limits.yaml`, R2).

## Verification Results (Measured)

1. URDF: `xacro virtual_arm.urdf.xacro` → 7,320 bytes; `check_urdf` shows the 6-link chain. SRDF XML parsing succeeded.
2. Launch: `/move_group`, `/robot_state_publisher`, `/controller_manager`, `/virtual_arm_controller`, and `/virtual_gripper_controller` present in node list. Actions `/move_action`, `/execute_trajectory`, `/virtual_arm_controller/follow_joint_trajectory`, and `/virtual_gripper_controller/gripper_cmd` present.
3. Planning + execution: `planning_smoke.py` (Python, since deleted in the C++ port) output `PLAN_OK points=13 duration=1.000s` / `EXECUTE_OK joint_states match target`. Confirmed `/joint_states` matches `target` (`0.4, -0.5, 0.6, 0.2`).
4. RViz: Loaded config with `-d` and ran for 12 s with zero errors (exited manually).
5. Final launch log: 0 occurrences of `Cannot infer URDF/SRDF`, `Could not find the planner configuration`, or `ERROR`.
6. URDF swap check: Launched with `urdf_file:=/tmp/virtual_arm_swap.urdf.xacro` (identical content under a different filename); `/move_group` and `/move_action` appeared and `PLAN_OK points=12` / `EXECUTE_OK joint_states match target` succeeded with zero changes to SRDF, controller, OMPL, or RViz configs.

### Remaining Known Warnings (Non-Blocking)

- `controller_manager`: FIFO RT scheduling unavailable (insufficient permissions); periodic overrun warning appears once at startup.
- `occupancy_map_monitor`: No 3D sensor plugin defined (intentionally unset since point clouds are unused).
- `position_controllers/GripperActionController` is deprecated (`parallel_gripper_controllers` is not installed).

## Pending / Next Steps

- Connect the arm to the physical robot URDF in Gazebo (this run used mock hardware only).
- Finalize physical arm dimensions, joint limits, and joint state feedback (`[NEEDS VERIFICATION]`) before designing the hardware MoveIt config.
- Implement gripper grasping and G2.
- Do not commit until hardware `comm_check` passes all 3 steps (`AGENTS.md` §3). Because this has not been run yet, **no commit, merge, or push has been performed**.
