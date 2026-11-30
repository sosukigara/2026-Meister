#!/usr/bin/env python3
"""Eye-in-hand multi-object autonomous pick-and-place orchestrator for MoveIt 2."""

from collections import deque
import json
import math
import os
import sys
import threading
import time
from typing import Deque, Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_ik_4dof import ArmGeometry, forward_kinematics_4dof  # noqa: E402
from grasp_core import (  # noqa: E402
    build_grasp_plan,
    CameraConfig,
    DetectionItem,
    GraspConfig,
    GraspPlan,
    JointStateInterpolator,
    project_detection_with_weight,
    resolve_target_grasp_z,
    select_grasp_candidate,
    StabilityGate,
    TargetPoseEstimator,
)
from grasp_visualizer import (  # noqa: E402
    build_display_robot_state,
    build_rviz_markers,
    sample_joint_trajectory_tcp,
)


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _run_ros_node() -> None:
    from control_msgs.action import GripperCommand
    from geometry_msgs.msg import PoseStamped
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import (
        Constraints,
        DisplayRobotState,
        JointConstraint,
        MotionPlanRequest,
    )
    from nav_msgs.msg import Path
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from vision_msgs.msg import Detection2DArray
    from visualization_msgs.msg import MarkerArray

    class AutoGraspNode(Node):
        """ROS 2 node linking eye-in-hand vision, strict grasp verification, and RViz HUD."""

        JOINT_NAMES = (
            'virtual_joint1',
            'virtual_joint2',
            'virtual_joint3',
            'virtual_joint4',
        )

        def __init__(self) -> None:
            """Load parameters, create MoveIt clients, and start telemetry/RViz publishers."""
            super().__init__('auto_grasp_node')
            self._cb_group = ReentrantCallbackGroup()
            self._lock = threading.Lock()
            self._busy = True
            self._state = 'INIT_SCAN'
            self._last_cycle_end = 0.0
            self._latest_target_xyz: Optional[Tuple[float, float, float]] = None
            self._latest_label = ''
            self._latest_detections: List[DetectionItem] = []
            self._latest_detected_3d: List[
                Tuple[str, float, Tuple[float, float, float], bool]
            ] = []
            self._latest_det_stamp = 0.0
            self._latest_det_ros_sec = 0.0
            self._current_joints: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
            self._gripper_pos_m = 0.04
            self._joints_ready = False
            self._joint_interp = JointStateInterpolator(max_samples=256)
            self._pose_estimator = TargetPoseEstimator(
                window_size=12, huber_delta_m=0.002, outlier_gate_m=0.045
            )

            self._picked_models: List[str] = []
            self._planned_waypoints: List[Tuple[str, Tuple[float, float, float]]] = []
            self._planned_tcp_pts: List[Tuple[float, float, float]] = []
            self._tcp_trail: Deque[Tuple[float, float, float]] = deque(maxlen=350)
            self._last_align_err_mm: Optional[float] = None
            self._last_grasp_result: Optional[Dict[str, object]] = None
            self._last_grasp_stamp = 0.0
            self._last_grasp_summary = 'IDLE'

            self.auto_start = bool(self.declare_parameter('auto_start', True).value)
            self.init_look_floor = bool(
                self.declare_parameter('init_look_floor', True).value
            )
            self.verify_grasp = bool(
                self.declare_parameter('verify_grasp_result', True).value
            )
            det_topic = str(self.declare_parameter('detection_topic', '/detections').value)
            self.base_frame = str(
                self.declare_parameter('base_frame', 'virtual_arm_base_link').value
            )
            self.arm_group = str(
                self.declare_parameter('arm_group_name', 'virtual_arm').value
            )
            self.pipeline_transit = str(
                self.declare_parameter('planning_pipeline_transit', 'ompl').value
            )
            self.planner_transit = str(
                self.declare_parameter('planner_id_transit', 'RRTConnect').value
            )
            self.pipeline_linear = str(
                self.declare_parameter(
                    'planning_pipeline_linear', 'pilz_industrial_motion_planner'
                ).value
            )
            self.planner_linear = str(
                self.declare_parameter('planner_id_linear', 'LIN').value
            )
            self.use_pilz_lin = bool(self.declare_parameter('use_pilz_lin', True).value)
            self.vel_scale = float(self.declare_parameter('velocity_scaling', 0.85).value)
            self.acc_scale = float(
                self.declare_parameter('acceleration_scaling', 0.85).value
            )
            self.lin_vel_scale = float(
                self.declare_parameter('linear_velocity_scaling', 0.60).value
            )
            self.lin_acc_scale = float(
                self.declare_parameter('linear_acceleration_scaling', 0.50).value
            )
            self.rviz_rate_hz = max(
                1.0, float(self.declare_parameter('rviz_publish_rate_hz', 60.0).value)
            )
            self.geometry_verified = bool(
                self.declare_parameter('geometry_verified', False).value
            )
            self._gate_warned = False

            cam_xyz = self.declare_parameter('camera_xyz', [0.10, 0.0, 0.32]).value
            cam_wrist_xyz = self.declare_parameter(
                'camera_wrist_xyz', [-0.045, 0.0, 0.030]
            ).value
            cam_wrist_rpy = self.declare_parameter(
                'camera_wrist_rpy', [0.0, -math.pi * 0.5, 0.0]
            ).value
            self.cam_cfg = CameraConfig(
                width=int(self.declare_parameter('image_width', 640).value),
                height=int(self.declare_parameter('image_height', 480).value),
                hfov_rad=float(self.declare_parameter('horizontal_fov_rad', 1.047).value),
                eye_in_hand=bool(self.declare_parameter('eye_in_hand', True).value),
                wrist_xyz=tuple(float(v) for v in cam_wrist_xyz[:3]),
                wrist_rpy=tuple(float(v) for v in cam_wrist_rpy[:3]),
                xyz=tuple(float(v) for v in cam_xyz[:3]),
                pitch_rad=float(self.declare_parameter('camera_pitch_rad', 0.45).value),
            )
            self._cam_intr = self.cam_cfg.to_intrinsics()
            self._cam_mount = self.cam_cfg.to_mount()

            self.arm_geom = ArmGeometry(
                z0=float(self.declare_parameter('arm_z0_m', 0.13).value),
                l1=float(self.declare_parameter('arm_l1_m', 0.20).value),
                l2=float(self.declare_parameter('arm_l2_m', 0.18).value),
                l3=float(self.declare_parameter('arm_l3_m', 0.09).value),
            )
            look_j = self.declare_parameter(
                'look_floor_joints', [0.0, -0.35, 1.55, 1.65]
            ).value
            drop_j = self.declare_parameter(
                'drop_joints', [1.571, 0.466, 1.437, 1.239]
            ).value
            stow_j = self.declare_parameter(
                'stow_joints', [0.0, -0.80, 1.50, 0.90]
            ).value
            self.grasp_cfg = GraspConfig(
                grasp_plane_z=float(self.declare_parameter('grasp_plane_z', 0.045).value),
                approach_height_m=float(
                    self.declare_parameter('approach_height_m', 0.12).value
                ),
                inspect_height_m=float(
                    self.declare_parameter('inspect_height_m', 0.16).value
                ),
                lift_height_m=float(self.declare_parameter('lift_height_m', 0.17).value),
                tip_pitch_rad=float(
                    self.declare_parameter('tip_pitch_rad', math.pi).value
                ),
                pitch_search_deg=float(
                    self.declare_parameter('pitch_search_deg', 25.0).value
                ),
                workspace_min_r=float(
                    self.declare_parameter('workspace_min_r', 0.15).value
                ),
                workspace_max_r=float(
                    self.declare_parameter('workspace_max_r', 0.36).value
                ),
                gripper_open_m=float(
                    self.declare_parameter('gripper_open_m', 0.04).value
                ),
                gripper_close_m=float(
                    self.declare_parameter('gripper_close_m', 0.0).value
                ),
                visual_align_enabled=bool(
                    self.declare_parameter('visual_align_enabled', True).value
                ),
                align_tolerance_m=float(
                    self.declare_parameter('align_tolerance_m', 0.005).value
                ),
                max_align_iters=int(self.declare_parameter('max_align_iters', 2).value),
                align_settle_sec=float(
                    self.declare_parameter('align_settle_sec', 0.15).value
                ),
                mission_target_count=int(
                    self.declare_parameter('mission_target_count', 3).value
                ),
                look_floor_joints=tuple(float(v) for v in look_j[:4]),
                drop_joints=tuple(float(v) for v in drop_j[:4]),
                stow_joints=tuple(float(v) for v in stow_j[:4]),
            )

            self.target_classes = list(
                self.declare_parameter(
                    'target_classes',
                    [
                        'grasp_red_can',
                        'grasp_green_bottle',
                        'grasp_orange_ball',
                        'bottle',
                        'cup',
                        'book',
                        'cell phone',
                        'remote',
                        'sports ball',
                        'apple',
                        'orange',
                    ],
                ).value
            )
            self.min_conf = float(self.declare_parameter('min_confidence', 0.35).value)
            self.max_width_ratio = float(
                self.declare_parameter('max_box_width_ratio', 0.65).value
            )
            self.cooldown_sec = float(self.declare_parameter('cooldown_sec', 0.35).value)
            self.gate = StabilityGate(
                required_frames=int(self.declare_parameter('confirm_frames', 2).value),
                max_pixel_jump=float(self.declare_parameter('max_pixel_jump', 35.0).value),
            )

            self.move_client = ActionClient(
                self, MoveGroup, 'move_action', callback_group=self._cb_group
            )
            self.grip_client = ActionClient(
                self,
                GripperCommand,
                'virtual_gripper_controller/gripper_cmd',
                callback_group=self._cb_group,
            )
            self.marker_pub = self.create_publisher(MarkerArray, '/auto_grasp/markers', 10)
            self.tcp_path_pub = self.create_publisher(Path, '/auto_grasp/tcp_path', 10)
            self.planned_path_pub = self.create_publisher(
                Path, '/auto_grasp/planned_path', 10
            )
            self.start_state_pub = self.create_publisher(
                DisplayRobotState, '/auto_grasp/start_robot_state', 10
            )
            self.goal_state_pub = self.create_publisher(
                DisplayRobotState, '/auto_grasp/goal_robot_state', 10
            )
            self.state_pub = self.create_publisher(String, '/auto_grasp/state', 10)
            self.telemetry_pub = self.create_publisher(
                String, '/auto_grasp/telemetry', 10
            )
            self.target_pub = self.create_publisher(
                String, '/auto_grasp/active_target', 10
            )

            self.create_subscription(
                JointState,
                '/joint_states',
                self._on_joint_states,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                Detection2DArray,
                det_topic,
                self._on_detections,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                String,
                '/auto_grasp/grasp_result',
                self._on_grasp_result,
                10,
                callback_group=self._cb_group,
            )
            self.create_service(
                Trigger,
                '~/trigger_grasp',
                self._on_trigger_grasp,
                callback_group=self._cb_group,
            )
            self.create_service(
                Trigger,
                '~/reset_to_search',
                self._on_reset_search,
                callback_group=self._cb_group,
            )
            self._cached_tcp_len = -1
            self._cached_tcp_path: Optional[Path] = None
            self._cached_planned_key: Optional[Tuple[int, Tuple[float, float, float]]] = None
            self._cached_planned_path: Optional[Path] = None
            self._telem_counter = 0
            self.create_timer(
                1.0 / self.rviz_rate_hz, self._publish_status, callback_group=self._cb_group
            )

            threading.Thread(target=self._startup_sequence, daemon=True).start()
            self.get_logger().info(
                f'auto_grasp_node ready (mission={self.grasp_cfg.mission_target_count} objects, '
                f'eye_in_hand={self.cam_cfg.eye_in_hand})'
            )

        def _geometry_ok(self) -> bool:
            """Fail closed while real-arm geometry is still unmeasured (R4)."""
            if self.geometry_verified:
                return True
            if not self._gate_warned:
                self.get_logger().error(
                    'geometry_verified=false: refusing arm and gripper motion. '
                    'Measure camera extrinsics, link lengths, grasp plane and '
                    'postures, update auto_grasp_real.yaml, then enable the gate '
                    '(★要確認★).'
                )
                self._gate_warned = True
            return False

        def _publish_endpoint_states(
            self,
            start_joints: Sequence[float],
            goal_joints: Sequence[float],
            gripper_open_m: Optional[float] = None,
        ) -> None:
            """Publish only start and goal URDF poses to RViz (no continuous blue trail)."""
            now = self.get_clock().now().to_msg()
            g_pos = (
                self.grasp_cfg.gripper_open_m
                if gripper_open_m is None
                else float(gripper_open_m)
            )
            self.start_state_pub.publish(
                build_display_robot_state(
                    self.JOINT_NAMES,
                    start_joints,
                    gripper_pos_m=g_pos,
                    stamp=now,
                    rgba=(0.12, 0.90, 0.45, 0.45),
                )
            )
            self.goal_state_pub.publish(
                build_display_robot_state(
                    self.JOINT_NAMES,
                    goal_joints,
                    gripper_pos_m=self.grasp_cfg.gripper_close_m,
                    stamp=now,
                    rgba=(0.98, 0.62, 0.12, 0.55),
                )
            )

        def _startup_sequence(self) -> None:
            try:
                if not self.move_client.wait_for_server(timeout_sec=30.0):
                    self.get_logger().error('Timed out waiting for /move_action server.')
                    return
                time.sleep(0.8)
                if self.init_look_floor and self._geometry_ok():
                    self._set_state('INIT_SCAN')
                    self._command_gripper(self.grasp_cfg.gripper_open_m)
                    self._move_to_joints(self.grasp_cfg.look_floor_joints, linear=False)
            finally:
                with self._lock:
                    self._busy = False
                self._set_state(
                    'SEARCHING' if self.geometry_verified else 'GEOMETRY_UNVERIFIED'
                )

        def _on_joint_states(self, msg: JointState) -> None:
            idx_map = {name: i for i, name in enumerate(msg.name)}
            if not all(j in idx_map for j in self.JOINT_NAMES):
                return
            if max(idx_map[j] for j in self.JOINT_NAMES) >= len(msg.position):
                return
            joints = tuple(float(msg.position[idx_map[j]]) for j in self.JOINT_NAMES)
            g_pos = self._gripper_pos_m
            if 'virtual_gripper_joint' in idx_map:
                gi = idx_map['virtual_gripper_joint']
                if gi < len(msg.position):
                    g_pos = float(msg.position[gi])

            stamp_s = _stamp_to_sec(msg.header.stamp)
            tcp = forward_kinematics_4dof(
                joints, self.arm_geom
            )  # type: ignore[arg-type]
            tx, ty, tz, _ = tcp
            with self._lock:
                self._current_joints = joints  # type: ignore[assignment]
                self._gripper_pos_m = g_pos
                self._joints_ready = True
                if stamp_s > 0.0:
                    self._joint_interp.push(stamp_s, joints)  # type: ignore[arg-type]
                if not self._tcp_trail or math.dist(self._tcp_trail[-1], (tx, ty, tz)) > 0.004:
                    self._tcp_trail.append((tx, ty, tz))

        def _on_grasp_result(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            with self._lock:
                self._last_grasp_result = data
                self._last_grasp_stamp = time.monotonic()
                if data.get('attached'):
                    self._last_grasp_summary = (
                        f'OK {data.get("model")} (err {data.get("error_mm")} mm)'
                    )
                else:
                    self._last_grasp_summary = (
                        f'MISS ({data.get("reason")}, dxy={data.get("d_xy_mm")} mm)'
                    )

        def _set_state(self, state: str) -> None:
            self._state = state
            msg = String()
            msg.data = (
                f'{state}:{self._latest_label}' if self._latest_label else state
            )
            self.state_pub.publish(msg)

        def _to_path_msg(self, pts: Sequence[Tuple[float, float, float]], stamp) -> Path:
            path = Path()
            path.header.frame_id = self.base_frame
            path.header.stamp = stamp
            for x, y, z in pts:
                ps = PoseStamped()
                ps.header.frame_id = self.base_frame
                ps.header.stamp = stamp
                ps.pose.position.x = float(x)
                ps.pose.position.y = float(y)
                ps.pose.position.z = float(z)
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            return path

        def _publish_status(self) -> None:
            now = self.get_clock().now().to_msg()
            with self._lock:
                joints = self._current_joints
                g_pos = self._gripper_pos_m
                det_3d = list(self._latest_detected_3d)
                target_xyz = self._latest_target_xyz
                label = self._latest_label
                waypoints = list(self._planned_waypoints)
                planned_pts = list(self._planned_tcp_pts)
                trail_pts = list(self._tcp_trail)
                picked = list(self._picked_models)
                align_mm = self._last_align_err_mm
                grasp_summary = self._last_grasp_summary
                busy = self._busy
                state = self._state

            markers = build_rviz_markers(
                base_frame=self.base_frame,
                stamp=now,
                state=state,
                joints=joints,
                gripper_pos_m=g_pos,
                geom=self.arm_geom,
                intrinsics=self._cam_intr,
                mount=self._cam_mount,
                workspace_min_r=self.grasp_cfg.workspace_min_r,
                workspace_max_r=self.grasp_cfg.workspace_max_r,
                grasp_plane_z=self.grasp_cfg.grasp_plane_z,
                approach_height_m=self.grasp_cfg.approach_height_m,
                detected_3d=det_3d,
                active_target_xyz=target_xyz,
                active_label=label,
                planned_waypoints=waypoints,
                picked_models=picked,
                mission_total=self.grasp_cfg.mission_target_count,
                last_align_err_mm=align_mm,
                last_grasp_summary=grasp_summary,
                busy=busy,
            )
            self.marker_pub.publish(markers)
            if self._cached_tcp_path is None or len(trail_pts) != self._cached_tcp_len:
                self._cached_tcp_path = self._to_path_msg(trail_pts, now)
                self._cached_tcp_len = len(trail_pts)
            else:
                self._cached_tcp_path.header.stamp = now
            self.tcp_path_pub.publish(self._cached_tcp_path)

            plan_key = (len(planned_pts), planned_pts[-1] if planned_pts else (0.0, 0.0, 0.0))
            if self._cached_planned_path is None or plan_key != self._cached_planned_key:
                self._cached_planned_path = self._to_path_msg(planned_pts, now)
                self._cached_planned_key = plan_key
            else:
                self._cached_planned_path.header.stamp = now
            self.planned_path_pub.publish(self._cached_planned_path)

            # Publish telemetry JSON at ~15 Hz (every 4th tick at 60 Hz) so the
            # JSON serialization cost does not scale with the 60 Hz display rate.
            self._telem_counter += 1
            if self._telem_counter >= max(1, int(round(self.rviz_rate_hz / 15.0))):
                self._telem_counter = 0
                tx, ty, tz, _ = forward_kinematics_4dof(joints, self.arm_geom)
                telem = String()
                telem.data = json.dumps(
                    {
                        'state': state,
                        'target': label,
                        'picked_count': len(picked),
                        'mission_total': self.grasp_cfg.mission_target_count,
                        'picked': picked,
                        'tcp_mm': [
                            round(tx * 1000.0, 1),
                            round(ty * 1000.0, 1),
                            round(tz * 1000.0, 1),
                        ],
                        'align_err_mm': align_mm,
                        'last_grasp': grasp_summary,
                    }
                )
                self.telemetry_pub.publish(telem)

        def _on_detections(self, msg: Detection2DArray) -> None:
            items: List[DetectionItem] = []
            for det in msg.detections:
                if not det.results:
                    continue
                hyp = det.results[0].hypothesis
                items.append(
                    DetectionItem(
                        label=det.id or hyp.class_id,
                        class_id=hyp.class_id,
                        score=float(hyp.score),
                        cx=float(det.bbox.center.position.x),
                        cy=float(det.bbox.center.position.y),
                        width=float(det.bbox.size_x),
                        height=float(det.bbox.size_y),
                    )
                )

            det_ros_sec = _stamp_to_sec(msg.header.stamp)
            with self._lock:
                self._latest_detections = items
                self._latest_det_stamp = time.monotonic()
                self._latest_det_ros_sec = det_ros_sec
                joints = self._joint_interp.lookup(det_ros_sec, self._current_joints)
                is_stationary = self._joint_interp.is_stationary(
                    window_sec=0.05, max_delta_rad=0.008
                )
                joints_ready = self._joints_ready
                busy = self._busy
                picked_set = set(self._picked_models)

            if self.cam_cfg.eye_in_hand and not joints_ready:
                return

            det_3d_list: List[Tuple[str, float, Tuple[float, float, float], bool]] = []
            projected_map: Dict[str, Tuple[Tuple[float, float, float], float, bool]] = {}
            for item in items:
                gz_z = resolve_target_grasp_z(item.label, self.grasp_cfg.grasp_plane_z)
                proj = project_detection_with_weight(
                    item,
                    self.cam_cfg,
                    gz_z,
                    joints,
                    geom=self.arm_geom,
                    intrinsics=self._cam_intr,
                    mount=self._cam_mount,
                    min_r=self.grasp_cfg.workspace_min_r,
                    max_r=self.grasp_cfg.workspace_max_r,
                )
                if proj is not None:
                    pt, weight, is_clean = proj
                    projected_map[item.label.strip().lower()] = (pt, weight, is_clean)
                    in_ws = item.label not in picked_set
                    if in_ws and not busy and is_stationary:
                        fused = self._pose_estimator.add_observation(
                            item.label, pt, weight=weight
                        )
                        det_3d_list.append((item.label, item.score, fused, in_ws))
                    elif in_ws:
                        cur_est = self._pose_estimator.estimate(item.label) or pt
                        det_3d_list.append((item.label, item.score, cur_est, in_ws))
                    else:
                        det_3d_list.append((item.label, item.score, pt, in_ws))
            with self._lock:
                self._latest_detected_3d = det_3d_list

            if busy or self._state == 'MISSION_COMPLETE':
                return

            candidate = select_grasp_candidate(
                items,
                self.target_classes,
                self.min_conf,
                self.max_width_ratio,
                self.cam_cfg.width,
                exclude_labels=picked_set,
            )
            if candidate is None:
                self.gate.reset()
                return

            cand_key = candidate.label.strip().lower()
            if cand_key not in projected_map:
                self.gate.reset()
                return
            xyz = self._pose_estimator.estimate(candidate.label) or projected_map[cand_key][0]

            self._latest_target_xyz = xyz
            self._latest_label = candidate.label
            locked, _ = self.gate.update(candidate)
            if not locked or not self.auto_start:
                return

            if time.monotonic() - self._last_cycle_end < self.cooldown_sec:
                return
            self._start_grasp_async(xyz, candidate.label)

        def _on_trigger_grasp(self, _req, res):
            if self._latest_target_xyz is None:
                res.success = False
                res.message = 'No valid target localized yet.'
                return res
            started = self._start_grasp_async(
                self._latest_target_xyz, self._latest_label
            )
            res.success = started
            res.message = 'Grasp cycle started.' if started else 'Arm is busy.'
            return res

        def _on_reset_search(self, _req, res):
            if not self._geometry_ok():
                res.success = False
                res.message = 'Geometry unverified; arm motion is blocked.'
                return res
            if self._busy:
                res.success = False
                res.message = 'Arm is busy.'
                return res
            with self._lock:
                self._picked_models.clear()
                self._tcp_trail.clear()
                self._planned_waypoints.clear()
                self._planned_tcp_pts.clear()
                self._pose_estimator.clear()
                self._last_grasp_summary = 'RESET'
            threading.Thread(
                target=self._move_to_joints,
                args=(self.grasp_cfg.look_floor_joints, False),
                daemon=True,
            ).start()
            self._set_state('SEARCHING')
            res.success = True
            res.message = 'Mission reset; moving to look_floor posture.'
            return res

        def _start_grasp_async(
            self, target_xyz: Tuple[float, float, float], label: str
        ) -> bool:
            if not self._geometry_ok():
                return False
            with self._lock:
                if self._busy:
                    return False
                self._busy = True
            threading.Thread(
                target=self._execute_pick_and_place,
                args=(target_xyz, label),
                daemon=True,
            ).start()
            return True

        def _move_to_joints(
            self, joints: Sequence[float], linear: bool = False
        ) -> bool:
            if not self._geometry_ok():
                return False
            if not self.move_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error('MoveGroup action server unavailable.')
                return False

            with self._lock:
                start_q = self._current_joints
            self._publish_endpoint_states(start_q, joints)

            def _send(pipeline: str, planner: str, is_linear: bool = False) -> bool:
                req = MotionPlanRequest()
                req.group_name = self.arm_group
                req.pipeline_id = pipeline
                req.planner_id = planner
                req.num_planning_attempts = 3
                req.allowed_planning_time = 1.5
                req.max_velocity_scaling_factor = (
                    self.lin_vel_scale if is_linear else self.vel_scale
                )
                req.max_acceleration_scaling_factor = (
                    self.lin_acc_scale if is_linear else self.acc_scale
                )

                constraints = Constraints()
                for name, val in zip(self.JOINT_NAMES, joints):
                    jc = JointConstraint()
                    jc.joint_name = name
                    jc.position = float(val)
                    jc.tolerance_above = 0.0005
                    jc.tolerance_below = 0.0005
                    jc.weight = 1.0
                    constraints.joint_constraints.append(jc)
                req.goal_constraints.append(constraints)

                goal = MoveGroup.Goal()
                goal.request = req
                goal.planning_options.plan_only = False
                goal.planning_options.replan = True
                goal.planning_options.replan_attempts = 2

                future = self.move_client.send_goal_async(goal)
                done = threading.Event()
                future.add_done_callback(lambda _: done.set())
                if not done.wait(timeout=10.0):
                    return False
                handle = future.result()
                if handle is None or not handle.accepted:
                    return False

                res_future = handle.get_result_async()
                res_done = threading.Event()
                res_future.add_done_callback(lambda _: res_done.set())
                if not res_done.wait(timeout=20.0):
                    return False
                result = res_future.result()
                return result is not None and result.result.error_code.val == 1

            if linear and self.use_pilz_lin:
                if _send(self.pipeline_linear, self.planner_linear, is_linear=True):
                    return True
                self.get_logger().warn('Pilz LIN failed; falling back to OMPL.')
            return _send(self.pipeline_transit, self.planner_transit, is_linear=False)

        def _command_gripper(self, position_m: float) -> bool:
            if not self._geometry_ok():
                return False
            if not self.grip_client.wait_for_server(timeout_sec=3.0):
                self.get_logger().warn('Gripper action server unavailable.')
                return False
            goal = GripperCommand.Goal()
            goal.command.position = float(position_m)
            goal.command.max_effort = 20.0
            future = self.grip_client.send_goal_async(goal)
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(timeout=5.0):
                return False
            handle = future.result()
            if handle is None or not handle.accepted:
                return False
            res_future = handle.get_result_async()
            res_done = threading.Event()
            res_future.add_done_callback(lambda _: res_done.set())
            if not res_done.wait(timeout=8.0):
                return False
            result = res_future.result()
            return result is not None and bool(result.result.reached_goal)

        def _update_planned_visuals(self, plan: GraspPlan) -> None:
            drop_xyz = forward_kinematics_4dof(plan.drop_joints, self.arm_geom)[:3]
            with self._lock:
                start_q = self._current_joints
                self._planned_waypoints = [
                    ('1:PRE', plan.pre_grasp_xyz),
                    ('2:GRASP', plan.target_xyz),
                    ('3:LIFT', plan.lift_xyz),
                    ('4:DROP', drop_xyz),
                ]
                self._planned_tcp_pts = sample_joint_trajectory_tcp(
                    [
                        start_q,
                        plan.pre_grasp_joints,
                        plan.grasp_joints,
                        plan.lift_joints,
                        plan.drop_joints,
                    ],
                    self.arm_geom,
                )
            self._publish_endpoint_states(start_q, plan.grasp_joints)

        def _refine_target_eye_in_hand(
            self,
            current_target: Tuple[float, float, float],
            label: str,
        ) -> Tuple[float, float, float]:
            if not self.cam_cfg.eye_in_hand or not self.grasp_cfg.visual_align_enabled:
                return current_target

            refined = current_target
            obj_z = current_target[2]
            local_est = TargetPoseEstimator(
                window_size=8, huber_delta_m=0.002, outlier_gate_m=0.035
            )
            local_est.add_observation(label, current_target, weight=0.15)

            for iteration in range(self.grasp_cfg.max_align_iters):
                time.sleep(self.grasp_cfg.align_settle_sec)
                # Collect up to 4 distinct clean frames (deduplicated by ROS stamp).
                clean_hits = 0
                last_used_ros = -1.0
                deadline = time.monotonic() + 0.65
                while clean_hits < 4 and time.monotonic() < deadline:
                    with self._lock:
                        items = list(self._latest_detections)
                        stamp = self._latest_det_stamp
                        det_ros = self._latest_det_ros_sec
                        joints = self._joint_interp.lookup(det_ros, self._current_joints)
                    if time.monotonic() - stamp > 0.8:
                        break
                    if det_ros > 0.0 and det_ros <= last_used_ros:
                        time.sleep(0.015)
                        continue
                    last_used_ros = det_ros
                    # Strictly lock onto the intended target label (never hijack another object).
                    cand = select_grasp_candidate(
                        items,
                        self.target_classes,
                        self.min_conf,
                        self.max_width_ratio,
                        self.cam_cfg.width,
                        preferred_label=label,
                        require_preferred=True,
                    )
                    if cand is None:
                        time.sleep(0.02)
                        continue
                    proj = project_detection_with_weight(
                        cand,
                        self.cam_cfg,
                        obj_z,
                        joints,
                        geom=self.arm_geom,
                        intrinsics=self._cam_intr,
                        mount=self._cam_mount,
                        min_r=self.grasp_cfg.workspace_min_r,
                        max_r=self.grasp_cfg.workspace_max_r,
                    )
                    if proj is None:
                        time.sleep(0.02)
                        continue
                    pt, weight, is_clean = proj
                    if is_clean or clean_hits == 0:
                        local_est.add_observation(label, pt, weight=weight * 2.5)
                        clean_hits += 1
                    time.sleep(0.015)

                measured = local_est.estimate(label)
                if measured is None or clean_hits == 0:
                    break

                err = math.hypot(measured[0] - refined[0], measured[1] - refined[1])
                with self._lock:
                    self._last_align_err_mm = round(err * 1000.0, 2)
                self.get_logger().info(
                    f'Eye-in-hand align iter {iteration + 1}: '
                    f'err={err * 1000.0:.1f} mm ({clean_hits} hits) -> '
                    f'({measured[0]:.3f}, {measured[1]:.3f})'
                )
                refined = measured
                self._latest_target_xyz = refined
                if err <= self.grasp_cfg.align_tolerance_m:
                    break

                with self._lock:
                    cur_q = self._current_joints
                hover_plan = build_grasp_plan(
                    refined,
                    self.grasp_cfg,
                    self.arm_geom,
                    ref_joints=cur_q,
                    mount=self._cam_mount,
                )
                if hover_plan is None:
                    break
                self._update_planned_visuals(hover_plan)
                hover_q = hover_plan.inspect_joints or hover_plan.pre_grasp_joints
                if not self._move_to_joints(hover_q, linear=True):
                    break

            return refined

        def _execute_pick_and_place(
            self, target_xyz: Tuple[float, float, float], label: str
        ) -> None:
            mission_done = False
            try:
                with self._lock:
                    cur_q = self._current_joints
                plan = build_grasp_plan(
                    target_xyz,
                    self.grasp_cfg,
                    self.arm_geom,
                    ref_joints=cur_q,
                    mount=self._cam_mount,
                )
                if plan is None:
                    self.get_logger().warn(
                        f'Target {label} at {target_xyz} is unreachable by 4-DOF IK.'
                    )
                    return

                self._update_planned_visuals(plan)
                target_msg = String()
                target_msg.data = label
                self.target_pub.publish(target_msg)

                self.get_logger().info(
                    f'Picking [{len(self._picked_models) + 1}/'
                    f'{self.grasp_cfg.mission_target_count}] '
                    f'{label} at ({target_xyz[0]:.3f}, {target_xyz[1]:.3f}, {target_xyz[2]:.3f})'
                )
                self._set_state('PRE_GRASP')
                self._command_gripper(self.grasp_cfg.gripper_open_m)

                # Move to camera-centered inspection hover so target sits at image center
                # with zero border clipping or gripper occlusion before vertical descent.
                stage1_joints = (
                    plan.inspect_joints
                    if (self.grasp_cfg.visual_align_enabled and plan.inspect_joints is not None)
                    else plan.pre_grasp_joints
                )
                if not self._move_to_joints(stage1_joints, linear=False):
                    return

                self._set_state('VISUAL_ALIGN')
                refined_xyz = self._refine_target_eye_in_hand(target_xyz, label)
                with self._lock:
                    cur_q = self._current_joints
                final_plan = (
                    build_grasp_plan(
                        refined_xyz,
                        self.grasp_cfg,
                        self.arm_geom,
                        ref_joints=cur_q,
                        mount=self._cam_mount,
                    )
                    or plan
                )
                self._update_planned_visuals(final_plan)

                # Align TCP directly over refined target before vertical descent.
                if plan.inspect_joints is not None:
                    if not self._move_to_joints(final_plan.pre_grasp_joints, linear=True):
                        return

                self._set_state('GRASPING')
                if not self._move_to_joints(final_plan.grasp_joints, linear=True):
                    return
                close_t = time.monotonic()
                self._command_gripper(self.grasp_cfg.gripper_close_m)
                time.sleep(0.20)

                # Lifting without a fresh attached=true result risks dropping an ungrasped object.
                if self.verify_grasp:
                    with self._lock:
                        fresh = self._last_grasp_stamp >= close_t
                        res = self._last_grasp_result
                    if not fresh or not isinstance(res, dict) or not res.get('attached', False):
                        self.get_logger().warn(
                            f'Grasp verification failed for {label}: {res}; aborting lift.'
                        )
                        self._set_state('GRASP_MISSED')
                        self._pose_estimator.clear(label)
                        self._command_gripper(self.grasp_cfg.gripper_open_m)
                        self._move_to_joints(final_plan.pre_grasp_joints, linear=True)
                        self._move_to_joints(self.grasp_cfg.look_floor_joints, linear=False)
                        return

                self._set_state('LIFTING')
                if not self._move_to_joints(final_plan.lift_joints, linear=True):
                    return

                self._set_state('DROPPING')
                if not self._move_to_joints(final_plan.drop_joints, linear=False):
                    return
                self._command_gripper(self.grasp_cfg.gripper_open_m)
                time.sleep(0.20)

                with self._lock:
                    if label not in self._picked_models:
                        self._picked_models.append(label)
                    self._pose_estimator.clear(label)
                    mission_done = (
                        len(self._picked_models) >= self.grasp_cfg.mission_target_count
                    )

                if mission_done:
                    self._set_state('MISSION_COMPLETE')
                    self.get_logger().info(
                        f'All {len(self._picked_models)} targets collected! Moving to stow.'
                    )
                    self._move_to_joints(self.grasp_cfg.stow_joints, linear=False)
                else:
                    self._set_state('RETURN_SCAN')
                    self._move_to_joints(self.grasp_cfg.look_floor_joints, linear=False)
            finally:
                self.gate.reset()
                self._last_cycle_end = time.monotonic()
                with self._lock:
                    self._busy = False
                    self._planned_waypoints.clear()
                    self._planned_tcp_pts.clear()
                if not mission_done:
                    self._set_state('SEARCHING')

    rclpy.init()
    node = AutoGraspNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    _run_ros_node()
