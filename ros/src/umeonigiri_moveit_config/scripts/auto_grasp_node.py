#!/usr/bin/env python3
"""Vision-guided autonomous pick-and-place orchestrator for MoveIt 2."""

from dataclasses import dataclass
import math
import os
import sys
import threading
import time
from typing import List, Optional, Sequence, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_ik_4dof import ArmGeometry, solve_ik_4dof  # noqa: E402


@dataclass(frozen=True)
class DetectionItem:
    """Normalized 2D object detection from vision_msgs/Detection2DArray."""

    label: str
    class_id: str
    score: float
    cx: float
    cy: float
    width: float
    height: float


@dataclass(frozen=True)
class CameraConfig:
    """Pinhole camera intrinsics and mounting pose in arm base frame."""

    width: int = 320
    height: int = 240
    hfov_rad: float = 1.047
    xyz: Tuple[float, float, float] = (0.10, 0.0, 0.32)
    pitch_rad: float = 0.45


@dataclass(frozen=True)
class GraspConfig:
    """Workspace, grasp heights, and posture targets for 4-DOF pick-and-place."""

    grasp_plane_z: float = 0.06
    approach_height_m: float = 0.08
    lift_height_m: float = 0.12
    tip_pitch_rad: float = math.pi
    workspace_min_r: float = 0.28
    workspace_max_r: float = 0.34
    gripper_open_m: float = 0.04
    gripper_close_m: float = 0.0
    look_floor_joints: Tuple[float, float, float, float] = (0.0, 0.35, 0.90, 0.60)
    drop_joints: Tuple[float, float, float, float] = (1.57, 0.30, 0.60, 0.40)
    stow_joints: Tuple[float, float, float, float] = (0.0, -0.80, 1.30, 0.80)


@dataclass(frozen=True)
class GraspPlan:
    """Verified joint-space waypoints for a full pick-and-place cycle."""

    target_xyz: Tuple[float, float, float]
    pre_grasp_xyz: Tuple[float, float, float]
    lift_xyz: Tuple[float, float, float]
    pre_grasp_joints: Tuple[float, float, float, float]
    grasp_joints: Tuple[float, float, float, float]
    lift_joints: Tuple[float, float, float, float]
    drop_joints: Tuple[float, float, float, float]
    stow_joints: Tuple[float, float, float, float]


class StabilityGate:
    """Require consecutive spatially consistent frames before locking target."""

    def __init__(self, required_frames: int = 4, max_pixel_jump: float = 35.0) -> None:
        """Initialize stability gate thresholds."""
        self.required_frames = max(1, int(required_frames))
        self.max_pixel_jump = float(max_pixel_jump)
        self._count = 0
        self._last_label = ''
        self._last_cx = 0.0
        self._last_cy = 0.0

    def reset(self) -> None:
        """Reset consecutive detection counter."""
        self._count = 0
        self._last_label = ''

    def update(self, item: Optional[DetectionItem]) -> Tuple[bool, int]:
        """Feed a frame's selected detection and return (locked, streak_count)."""
        if item is None:
            self.reset()
            return False, 0

        if self._count > 0 and item.label == self._last_label:
            dist = math.hypot(item.cx - self._last_cx, item.cy - self._last_cy)
            if dist <= self.max_pixel_jump:
                self._count += 1
            else:
                self._count = 1
        else:
            self._count = 1

        self._last_label = item.label
        self._last_cx = item.cx
        self._last_cy = item.cy
        return self._count >= self.required_frames, self._count


def select_grasp_candidate(
    detections: Sequence[DetectionItem],
    target_classes: Sequence[str],
    min_confidence: float = 0.35,
    max_width_ratio: float = 0.65,
    image_width: int = 320,
) -> Optional[DetectionItem]:
    """Select highest-confidence pickable detection within size and class limits."""
    allowed = {cls.strip().lower() for cls in target_classes if cls.strip()}
    img_w = max(1.0, float(image_width))
    best: Optional[DetectionItem] = None

    for det in detections:
        if det.score < min_confidence:
            continue
        if det.width / img_w > max_width_ratio:
            continue
        label_key = det.label.strip().lower()
        id_key = det.class_id.strip().lower()
        if allowed and label_key not in allowed and id_key not in allowed:
            continue
        if best is None or det.score > best.score:
            best = det
    return best


def pixel_to_arm_base_3d(
    u: float,
    v: float,
    cam: CameraConfig,
    plane_z: float,
    min_r: float = 0.28,
    max_r: float = 0.34,
) -> Optional[Tuple[float, float, float]]:
    """Project a camera pixel onto horizontal plane z=plane_z in arm base frame."""
    fx = (cam.width * 0.5) / math.tan(max(0.1, cam.hfov_rad) * 0.5)
    fy = fx
    cx = cam.width * 0.5
    cy = cam.height * 0.5

    # Optical ray in camera-forward frame: +X forward, +Y left, +Z up.
    ray_x = 1.0
    ray_y = -(u - cx) / fx
    ray_z = -(v - cy) / fy

    # Rotate by downward pitch (positive pitch_rad tilts camera nose downward).
    cp = math.cos(cam.pitch_rad)
    sp = math.sin(cam.pitch_rad)
    dir_x = cp * ray_x + sp * ray_z
    dir_y = ray_y
    dir_z = -sp * ray_x + cp * ray_z

    if dir_z >= -1e-4:
        return None

    t = (plane_z - cam.xyz[2]) / dir_z
    if t <= 0.0:
        return None

    x = cam.xyz[0] + t * dir_x
    y = cam.xyz[1] + t * dir_y
    r = math.hypot(x, y)
    if r < 1e-6:
        return (min_r, 0.0, plane_z)
    clamped_r = max(min_r, min(max_r, r))
    scale = clamped_r / r
    return (x * scale, y * scale, plane_z)


def build_grasp_plan(
    target_xyz: Tuple[float, float, float],
    cfg: GraspConfig,
    geom: ArmGeometry = ArmGeometry(),
) -> Optional[GraspPlan]:
    """Compute analytically verified IK waypoints for a pick-and-place cycle."""
    tx, ty, tz = target_xyz
    pre_xyz = (tx, ty, tz + cfg.approach_height_m)
    lift_xyz = (tx, ty, tz + cfg.lift_height_m)

    q_pre = solve_ik_4dof(pre_xyz[0], pre_xyz[1], pre_xyz[2], cfg.tip_pitch_rad, geom)
    q_grasp = solve_ik_4dof(tx, ty, tz, cfg.tip_pitch_rad, geom)
    q_lift = solve_ik_4dof(lift_xyz[0], lift_xyz[1], lift_xyz[2], cfg.tip_pitch_rad, geom)
    if q_pre is None or q_grasp is None or q_lift is None:
        return None

    return GraspPlan(
        target_xyz=target_xyz,
        pre_grasp_xyz=pre_xyz,
        lift_xyz=lift_xyz,
        pre_grasp_joints=q_pre,
        grasp_joints=q_grasp,
        lift_joints=q_lift,
        drop_joints=cfg.drop_joints,
        stow_joints=cfg.stow_joints,
    )


def _run_ros_node() -> None:
    from control_msgs.action import GripperCommand
    from geometry_msgs.msg import Point
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from vision_msgs.msg import Detection2DArray
    from visualization_msgs.msg import Marker, MarkerArray

    class AutoGraspNode(Node):
        """ROS 2 node linking vision detections to MoveIt 2 pick-and-place."""

        JOINT_NAMES = (
            'virtual_joint1',
            'virtual_joint2',
            'virtual_joint3',
            'virtual_joint4',
        )

        def __init__(self) -> None:
            """Load YAML parameters, create MoveIt clients, and start subscribers."""
            super().__init__('auto_grasp_node')
            self._cb_group = ReentrantCallbackGroup()
            self._lock = threading.Lock()
            self._busy = False
            self._state = 'SEARCHING'
            self._last_cycle_end = 0.0
            self._latest_target_xyz: Optional[Tuple[float, float, float]] = None
            self._latest_label = ''

            self.auto_start = bool(self.declare_parameter('auto_start', True).value)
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
                self.declare_parameter(
                    'planner_id_transit', 'RRTConnectkConfigDefault'
                ).value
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
            self.vel_scale = float(self.declare_parameter('velocity_scaling', 0.35).value)
            self.acc_scale = float(
                self.declare_parameter('acceleration_scaling', 0.35).value
            )

            cam_xyz = self.declare_parameter('camera_xyz', [0.10, 0.0, 0.32]).value
            self.cam_cfg = CameraConfig(
                width=int(self.declare_parameter('image_width', 320).value),
                height=int(self.declare_parameter('image_height', 240).value),
                hfov_rad=float(self.declare_parameter('horizontal_fov_rad', 1.047).value),
                xyz=(float(cam_xyz[0]), float(cam_xyz[1]), float(cam_xyz[2])),
                pitch_rad=float(self.declare_parameter('camera_pitch_rad', 0.45).value),
            )
            self.arm_geom = ArmGeometry(
                z0=float(self.declare_parameter('arm_z0_m', 0.13).value),
                l1=float(self.declare_parameter('arm_l1_m', 0.20).value),
                l2=float(self.declare_parameter('arm_l2_m', 0.18).value),
                l3=float(self.declare_parameter('arm_l3_m', 0.05).value),
            )
            look_j = self.declare_parameter(
                'look_floor_joints', [0.0, 0.35, 0.90, 0.60]
            ).value
            drop_j = self.declare_parameter(
                'drop_joints', [1.57, 0.30, 0.60, 0.40]
            ).value
            stow_j = self.declare_parameter(
                'stow_joints', [0.0, -0.80, 1.30, 0.80]
            ).value
            self.grasp_cfg = GraspConfig(
                grasp_plane_z=float(self.declare_parameter('grasp_plane_z', 0.06).value),
                approach_height_m=float(
                    self.declare_parameter('approach_height_m', 0.08).value
                ),
                lift_height_m=float(self.declare_parameter('lift_height_m', 0.12).value),
                tip_pitch_rad=float(
                    self.declare_parameter('tip_pitch_rad', math.pi).value
                ),
                workspace_min_r=float(
                    self.declare_parameter('workspace_min_r', 0.28).value
                ),
                workspace_max_r=float(
                    self.declare_parameter('workspace_max_r', 0.34).value
                ),
                gripper_open_m=float(
                    self.declare_parameter('gripper_open_m', 0.04).value
                ),
                gripper_close_m=float(
                    self.declare_parameter('gripper_close_m', 0.0).value
                ),
                look_floor_joints=tuple(float(v) for v in look_j[:4]),
                drop_joints=tuple(float(v) for v in drop_j[:4]),
                stow_joints=tuple(float(v) for v in stow_j[:4]),
            )

            self.target_classes = list(
                self.declare_parameter(
                    'target_classes',
                    ['bottle', 'cup', 'book', 'cell phone', 'remote', 'bus'],
                ).value
            )
            self.min_conf = float(self.declare_parameter('min_confidence', 0.35).value)
            self.max_width_ratio = float(
                self.declare_parameter('max_box_width_ratio', 0.65).value
            )
            self.cooldown_sec = float(self.declare_parameter('cooldown_sec', 3.0).value)
            self.gate = StabilityGate(
                required_frames=int(self.declare_parameter('confirm_frames', 4).value),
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
            self.state_pub = self.create_publisher(String, '/auto_grasp/state', 10)
            self.create_subscription(
                Detection2DArray,
                det_topic,
                self._on_detections,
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
            self.create_timer(0.2, self._publish_status, callback_group=self._cb_group)
            self.get_logger().info(
                f'auto_grasp_node ready (auto_start={self.auto_start}, topic={det_topic})'
            )

        def _set_state(self, state: str) -> None:
            self._state = state
            msg = String()
            msg.data = (
                f'{state}:{self._latest_label}' if self._latest_label else state
            )
            self.state_pub.publish(msg)

        def _publish_status(self) -> None:
            markers = MarkerArray()
            now = self.get_clock().now().to_msg()

            # Workspace outer ring.
            ring = Marker()
            ring.header.frame_id = self.base_frame
            ring.header.stamp = now
            ring.ns = 'workspace'
            ring.id = 0
            ring.type = Marker.LINE_STRIP
            ring.action = Marker.ADD
            ring.scale.x = 0.005
            ring.color.r = 0.2
            ring.color.g = 0.7
            ring.color.b = 1.0
            ring.color.a = 0.7
            for step in range(37):
                ang = (2.0 * math.pi * step) / 36.0
                pt = Point()
                pt.x = self.grasp_cfg.workspace_max_r * math.cos(ang)
                pt.y = self.grasp_cfg.workspace_max_r * math.sin(ang)
                pt.z = self.grasp_cfg.grasp_plane_z
                ring.points.append(pt)
            markers.markers.append(ring)

            # FSM state label above base.
            text = Marker()
            text.header.frame_id = self.base_frame
            text.header.stamp = now
            text.ns = 'state'
            text.id = 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.z = 0.48
            text.scale.z = 0.045
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 1.0
            text.text = (
                f'{self._state} ({self._latest_label})'
                if self._latest_label
                else self._state
            )
            markers.markers.append(text)

            # Target sphere and approach arrow when a target is localized.
            if self._latest_target_xyz is not None:
                tx, ty, tz = self._latest_target_xyz
                sphere = Marker()
                sphere.header.frame_id = self.base_frame
                sphere.header.stamp = now
                sphere.ns = 'target'
                sphere.id = 2
                sphere.type = Marker.SPHERE
                sphere.action = Marker.ADD
                sphere.pose.position.x = tx
                sphere.pose.position.y = ty
                sphere.pose.position.z = tz
                sphere.scale.x = 0.05
                sphere.scale.y = 0.05
                sphere.scale.z = 0.05
                sphere.color.r = 0.1 if self._busy else 1.0
                sphere.color.g = 0.9
                sphere.color.b = 0.2
                sphere.color.a = 0.9
                markers.markers.append(sphere)

                arrow = Marker()
                arrow.header.frame_id = self.base_frame
                arrow.header.stamp = now
                arrow.ns = 'target'
                arrow.id = 3
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                p_start = Point(x=tx, y=ty, z=tz + self.grasp_cfg.approach_height_m)
                p_end = Point(x=tx, y=ty, z=tz + 0.025)
                arrow.points = [p_start, p_end]
                arrow.scale.x = 0.012
                arrow.scale.y = 0.024
                arrow.color.r = 0.2
                arrow.color.g = 0.9
                arrow.color.b = 1.0
                arrow.color.a = 0.9
                markers.markers.append(arrow)

            self.marker_pub.publish(markers)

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

            candidate = select_grasp_candidate(
                items,
                self.target_classes,
                self.min_conf,
                self.max_width_ratio,
                self.cam_cfg.width,
            )
            if candidate is None:
                self.gate.reset()
                return

            xyz = pixel_to_arm_base_3d(
                candidate.cx,
                candidate.cy,
                self.cam_cfg,
                self.grasp_cfg.grasp_plane_z,
                self.grasp_cfg.workspace_min_r,
                self.grasp_cfg.workspace_max_r,
            )
            if xyz is None:
                return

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
            if self._busy:
                res.success = False
                res.message = 'Arm is busy.'
                return res
            threading.Thread(
                target=self._move_to_joints,
                args=(self.grasp_cfg.look_floor_joints, False),
                daemon=True,
            ).start()
            res.success = True
            res.message = 'Moving to look_floor posture.'
            return res

        def _start_grasp_async(
            self, target_xyz: Tuple[float, float, float], label: str
        ) -> bool:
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
            if not self.move_client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error('MoveGroup action server unavailable.')
                return False

            def _send(pipeline: str, planner: str) -> bool:
                req = MotionPlanRequest()
                req.group_name = self.arm_group
                req.pipeline_id = pipeline
                req.planner_id = planner
                req.num_planning_attempts = 5
                req.allowed_planning_time = 2.0
                req.max_velocity_scaling_factor = self.vel_scale
                req.max_acceleration_scaling_factor = self.acc_scale

                constraints = Constraints()
                for name, val in zip(self.JOINT_NAMES, joints):
                    jc = JointConstraint()
                    jc.joint_name = name
                    jc.position = float(val)
                    jc.tolerance_above = 0.02
                    jc.tolerance_below = 0.02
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
                if _send(self.pipeline_linear, self.planner_linear):
                    return True
                self.get_logger().warn('Pilz LIN failed; falling back to OMPL.')
            return _send(self.pipeline_transit, self.planner_transit)

        def _command_gripper(self, position_m: float) -> bool:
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
            return res_done.wait(timeout=8.0)

        def _execute_pick_and_place(
            self, target_xyz: Tuple[float, float, float], label: str
        ) -> None:
            try:
                plan = build_grasp_plan(target_xyz, self.grasp_cfg, self.arm_geom)
                if plan is None:
                    self.get_logger().warn(
                        f'Target {label} at {target_xyz} is unreachable by 4-DOF IK.'
                    )
                    return

                self.get_logger().info(
                    f'Starting pick-and-place for {label} at '
                    f'({target_xyz[0]:.3f}, {target_xyz[1]:.3f}, {target_xyz[2]:.3f})'
                )
                self._set_state('PRE_GRASP')
                self._command_gripper(self.grasp_cfg.gripper_open_m)
                if not self._move_to_joints(plan.pre_grasp_joints, linear=False):
                    return

                self._set_state('GRASPING')
                if not self._move_to_joints(plan.grasp_joints, linear=True):
                    return
                self._command_gripper(self.grasp_cfg.gripper_close_m)
                time.sleep(0.3)

                self._set_state('LIFTING')
                if not self._move_to_joints(plan.lift_joints, linear=True):
                    return

                self._set_state('DROPPING')
                if not self._move_to_joints(plan.drop_joints, linear=False):
                    return
                self._command_gripper(self.grasp_cfg.gripper_open_m)
                time.sleep(0.2)

                self._set_state('STOWING')
                self._move_to_joints(self.grasp_cfg.look_floor_joints, linear=False)
            finally:
                self.gate.reset()
                self._last_cycle_end = time.monotonic()
                with self._lock:
                    self._busy = False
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
