#!/usr/bin/env python3
"""Bridge MoveIt 2 actions to Gazebo Harmonic with strict 3D grasp verification."""

import json
import math
import os
import sys
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_ik_4dof import ArmGeometry, forward_kinematics_4dof  # noqa: E402
from arm_serial_bridge import interpolate_trajectory  # noqa: E402


ARM_JOINTS = (
    'virtual_joint1',
    'virtual_joint2',
    'virtual_joint3',
    'virtual_joint4',
)
GRIPPER_JOINTS = (
    'virtual_gripper_joint',
    'virtual_gripper_right_joint',
)
DEFAULT_GRASPABLE_MODELS = (
    'grasp_red_can',
    'grasp_green_bottle',
    'grasp_orange_box',
)


def resolve_gz_pose_model(
    frame_id: str,
    known_models: Sequence[str] = DEFAULT_GRASPABLE_MODELS,
) -> Optional[str]:
    """Match a Gazebo TF child_frame_id (exact, scoped '::', or '/') to a model name."""
    name = frame_id.strip()
    if not name:
        return None
    for model in known_models:
        if (
            name == model
            or name.startswith(f'{model}::')
            or name.startswith(f'{model}/')
            or name.endswith(f'/{model}')
        ):
            return model
    return None


def map_label_to_model(
    label: str,
    known_models: Sequence[str] = DEFAULT_GRASPABLE_MODELS,
) -> Optional[str]:
    """Resolve a vision target label to its Gazebo DetachableJoint model name."""
    key = label.strip().lower()
    if not key:
        return None
    for model in known_models:
        if key == model.lower():
            return model
    # Generic COCO class ids such as "bottle" are ambiguous on the workbench:
    # the red can and the green bottle share that class. Only explicit sim
    # labels and unambiguous color words are safe DetachableJoint attach keys.
    keyword_map = (
        ('red', 'grasp_red_can'),
        ('green', 'grasp_green_bottle'),
        ('orange', 'grasp_orange_box'),
        ('box', 'grasp_orange_box'),
    )
    for token, model in keyword_map:
        if token in key and model in known_models:
            return model
    return None


def evaluate_grasp_capture(
    tcp_xyz: Tuple[float, float, float],
    model_poses: Dict[str, Tuple[float, float, float]],
    known_models: Sequence[str] = DEFAULT_GRASPABLE_MODELS,
    xy_tol_m: float = 0.042,
    z_tol_m: float = 0.055,
    preferred_model: Optional[str] = None,
) -> Tuple[Optional[str], Dict[str, object]]:
    """Verify whether any graspable object sits inside the physical jaw capture envelope."""
    best_model: Optional[str] = None
    best_dist = float('inf')
    nearest_model: Optional[str] = None
    nearest_dist = float('inf')
    nearest_dxy = float('inf')
    nearest_dz = float('inf')
    nearest_obj_xyz: Optional[Tuple[float, float, float]] = None

    for model in known_models:
        if model not in model_poses:
            continue
        ox, oy, oz = model_poses[model]
        d_xy = math.hypot(tcp_xyz[0] - ox, tcp_xyz[1] - oy)
        d_z = abs(tcp_xyz[2] - oz)
        dist = math.hypot(d_xy, d_z)

        if dist < nearest_dist:
            nearest_dist = dist
            nearest_model = model
            nearest_dxy = d_xy
            nearest_dz = d_z
            nearest_obj_xyz = (ox, oy, oz)

        if d_xy <= xy_tol_m and d_z <= z_tol_m:
            # Slight preference for the intended target if two objects are close.
            rank_dist = dist - (0.008 if model == preferred_model else 0.0)
            if rank_dist < best_dist:
                best_dist = rank_dist
                best_model = model

    if best_model is not None:
        ox, oy, oz = model_poses[best_model]
        d_xy = math.hypot(tcp_xyz[0] - ox, tcp_xyz[1] - oy)
        d_z = abs(tcp_xyz[2] - oz)
        err = math.hypot(d_xy, d_z)
        return best_model, {
            'attached': True,
            'model': best_model,
            'error_mm': round(err * 1000.0, 2),
            'd_xy_mm': round(d_xy * 1000.0, 2),
            'd_z_mm': round(d_z * 1000.0, 2),
            'tcp_xyz': [round(v, 4) for v in tcp_xyz],
            'obj_xyz': [round(v, 4) for v in (ox, oy, oz)],
        }

    return None, {
        'attached': False,
        'model': '',
        'reason': 'no_pose_data' if nearest_model is None else 'out_of_jaw_envelope',
        'nearest_model': nearest_model or '',
        'error_mm': round(nearest_dist * 1000.0, 2) if nearest_model else -1.0,
        'd_xy_mm': round(nearest_dxy * 1000.0, 2) if nearest_model else -1.0,
        'd_z_mm': round(nearest_dz * 1000.0, 2) if nearest_model else -1.0,
        'tcp_xyz': [round(v, 4) for v in tcp_xyz],
        'obj_xyz': [round(v, 4) for v in nearest_obj_xyz] if nearest_obj_xyz else [],
    }


def _run_ros_node() -> None:
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    from geometry_msgs.msg import PoseStamped
    import rclpy
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Empty, Float64, String
    from tf2_msgs.msg import TFMessage

    class ArmGazeboBridge(Node):
        """Expose MoveIt action servers backed by Gazebo physics + 3D grasp check."""

        def __init__(self) -> None:
            """Set up Gazebo command publishers, pose tracker, and MoveIt action servers."""
            super().__init__('arm_gazebo_bridge')
            self._cb_group = ReentrantCallbackGroup()
            self._lock = threading.Lock()
            self.rate_hz = float(self.declare_parameter('control_rate_hz', 100.0).value)
            self.graspable_models = list(
                self.declare_parameter(
                    'graspable_models', list(DEFAULT_GRASPABLE_MODELS)
                ).value
            )
            self.gripper_close_threshold = float(
                self.declare_parameter('gripper_close_threshold_m', 0.015).value
            )
            self.settle_timeout_sec = float(
                self.declare_parameter('settle_timeout_sec', 1.2).value
            )
            self.settle_tol_rad = float(
                self.declare_parameter('settle_tolerance_rad', 0.025).value
            )
            self.gripper_settle_sec = float(
                self.declare_parameter('gripper_settle_sec', 0.20).value
            )
            self.grasp_xy_tol = float(
                self.declare_parameter('grasp_xy_tolerance_m', 0.042).value
            )
            self.grasp_z_tol = float(
                self.declare_parameter('grasp_z_tolerance_m', 0.055).value
            )
            self.arm_geom = ArmGeometry(
                z0=float(self.declare_parameter('arm_z0_m', 0.13).value),
                l1=float(self.declare_parameter('arm_l1_m', 0.20).value),
                l2=float(self.declare_parameter('arm_l2_m', 0.18).value),
                l3=float(self.declare_parameter('arm_l3_m', 0.09).value),
            )

            self._cmd_pos: Dict[str, float] = {j: 0.0 for j in ARM_JOINTS + GRIPPER_JOINTS}
            self._cmd_pos['virtual_gripper_joint'] = 0.04
            self._cmd_pos['virtual_gripper_right_joint'] = 0.04
            self._gz_pos: Dict[str, float] = dict(self._cmd_pos)
            self._gz_vel: Dict[str, float] = {j: 0.0 for j in ARM_JOINTS + GRIPPER_JOINTS}
            self._gz_received = False
            self._model_poses: Dict[str, Tuple[float, float, float]] = {}
            self._active_target_label = ''
            self._attached_model: Optional[str] = None

            self._cmd_pubs = {
                j: self.create_publisher(Float64, f'/gz/arm/{j}/cmd_pos', 10)
                for j in ARM_JOINTS + GRIPPER_JOINTS
            }
            self._attach_pubs = {
                m: self.create_publisher(Empty, f'/gz/arm/attach/{m}', 10)
                for m in self.graspable_models
            }
            self._detach_pubs = {
                m: self.create_publisher(Empty, f'/gz/arm/detach/{m}', 10)
                for m in self.graspable_models
            }

            self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
            self._grasp_res_pub = self.create_publisher(
                String, '/auto_grasp/grasp_result', 10
            )
            self.create_subscription(
                JointState,
                '/gz/arm/joint_states',
                self._on_gz_joint_states,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                TFMessage,
                '/gz/world/poses',
                self._on_world_poses,
                10,
                callback_group=self._cb_group,
            )
            # Direct per-model PoseStamped subscriptions avoid ros_gz_bridge's empty
            # child_frame_id bug on /world/<w>/pose/info -> TFMessage (ros_gz#172).
            for model in self.graspable_models:
                self.create_subscription(
                    PoseStamped,
                    f'/gz/model/{model}/pose',
                    lambda msg, m=model: self._on_model_pose(m, msg),
                    10,
                    callback_group=self._cb_group,
                )
            self._all_joint_names = list(ARM_JOINTS + GRIPPER_JOINTS)
            self._cmd_msgs = {j: Float64() for j in self._all_joint_names}
            self._js_msg = JointState()
            self._js_msg.name = self._all_joint_names
            self.create_subscription(
                String,
                '/auto_grasp/active_target',
                self._on_active_target,
                10,
                callback_group=self._cb_group,
            )

            self._arm_server = ActionServer(
                self,
                FollowJointTrajectory,
                'virtual_arm_controller/follow_joint_trajectory',
                execute_callback=self._execute_arm_trajectory,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=self._cb_group,
            )
            self._gripper_server = ActionServer(
                self,
                GripperCommand,
                'virtual_gripper_controller/gripper_cmd',
                execute_callback=self._execute_gripper,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=self._cb_group,
            )

            self.create_timer(
                1.0 / max(1.0, self.rate_hz),
                self._publish_loop,
                callback_group=self._cb_group,
            )
            self.get_logger().info(
                f'arm_gazebo_bridge ready ({self.rate_hz:.0f} Hz, '
                f'strict_3d_tol=xy:{self.grasp_xy_tol*1000:.0f}mm/z:{self.grasp_z_tol*1000:.0f}mm)'
            )

        def _now_sec(self) -> float:
            """Return ROS clock time in seconds (falls back to monotonic if clock is 0)."""
            ns = self.get_clock().now().nanoseconds
            return ns * 1e-9 if ns > 0 else time.monotonic()

        def _on_gz_joint_states(self, msg: JointState) -> None:
            with self._lock:
                for idx, name in enumerate(msg.name):
                    if name in self._gz_pos and idx < len(msg.position):
                        self._gz_pos[name] = float(msg.position[idx])
                        if idx < len(msg.velocity):
                            self._gz_vel[name] = float(msg.velocity[idx])
                self._gz_received = True

        def _on_model_pose(self, model: str, msg: PoseStamped) -> None:
            pos = msg.pose.position
            with self._lock:
                self._model_poses[model] = (float(pos.x), float(pos.y), float(pos.z))

        def _on_world_poses(self, msg: TFMessage) -> None:
            with self._lock:
                for tf in msg.transforms:
                    model = resolve_gz_pose_model(
                        tf.child_frame_id, self.graspable_models
                    )
                    if model is not None:
                        tr = tf.transform.translation
                        self._model_poses[model] = (float(tr.x), float(tr.y), float(tr.z))

        def _on_active_target(self, msg: String) -> None:
            with self._lock:
                self._active_target_label = msg.data.strip()

        def _publish_loop(self) -> None:
            names = self._all_joint_names
            with self._lock:
                cmds = [self._cmd_pos[j] for j in names]
                pos_src = self._gz_pos if self._gz_received else self._cmd_pos
                positions = [pos_src[j] for j in names]
                velocities = [self._gz_vel[j] for j in names]

            for name, val in zip(names, cmds):
                msg = self._cmd_msgs[name]
                msg.data = float(val)
                self._cmd_pubs[name].publish(msg)

            js = self._js_msg
            js.header.stamp = self.get_clock().now().to_msg()
            js.position = positions
            js.velocity = velocities
            self._js_pub.publish(js)

        def _execute_arm_trajectory(self, goal_handle):
            traj = goal_handle.request.trajectory
            result = FollowJointTrajectory.Result()
            if not traj.points or not traj.joint_names:
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                goal_handle.abort()
                return result

            idx_map = {name: i for i, name in enumerate(traj.joint_names)}
            missing = [j for j in ARM_JOINTS if j not in idx_map]
            if missing:
                self.get_logger().error(f'Trajectory missing joints: {missing}')
                result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
                goal_handle.abort()
                return result

            times_s: List[float] = []
            positions: List[List[float]] = []
            for pt in traj.points:
                t = float(pt.time_from_start.sec) + float(pt.time_from_start.nanosec) * 1e-9
                times_s.append(t)
                positions.append([float(pt.positions[idx_map[j]]) for j in ARM_JOINTS])

            duration = times_s[-1]
            dt = 1.0 / max(1.0, self.rate_hz)
            start = self._now_sec()

            while True:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    return result

                elapsed = max(0.0, self._now_sec() - start)
                sample = interpolate_trajectory(times_s, positions, min(elapsed, duration))
                with self._lock:
                    for j, val in zip(ARM_JOINTS, sample):
                        self._cmd_pos[j] = val

                if elapsed >= duration:
                    break
                time.sleep(dt)

            # Without Gazebo feedback the published /joint_states only echoes our
            # own commands, so reporting success would be unverified (R10).
            if not self._gz_received:
                self.get_logger().error(
                    'No /gz/arm/joint_states feedback; aborting unverified trajectory.'
                )
                result.error_code = (
                    FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                )
                goal_handle.abort()
                return result

            settle_deadline = self._now_sec() + self.settle_timeout_sec
            final_target = positions[-1]
            target_tcp = forward_kinematics_4dof(
                tuple(final_target), self.arm_geom
            )[:3]  # type: ignore[arg-type]
            converged = False
            last_errs: Dict[str, float] = {}
            while self._now_sec() < settle_deadline:
                with self._lock:
                    cur_q = tuple(self._gz_pos[j] for j in ARM_JOINTS)
                    cur_vel = max(abs(self._gz_vel[j]) for j in ARM_JOINTS)
                last_errs = {
                    j: q - target
                    for j, q, target in zip(ARM_JOINTS, cur_q, final_target)
                }
                max_err = max(abs(e) for e in last_errs.values())
                if max_err < self.settle_tol_rad:
                    converged = True
                    break
                if max_err < 0.025 and cur_vel < 0.03:
                    cur_tcp = forward_kinematics_4dof(
                        cur_q, self.arm_geom
                    )[:3]  # type: ignore[arg-type]
                    if math.dist(cur_tcp, target_tcp) < 0.0025:
                        converged = True
                        break
                time.sleep(0.01)

            if not converged:
                err_str = ', '.join(f'{k}={v:+.4f}' for k, v in last_errs.items())
                self.get_logger().error(
                    f'Gazebo joints did not converge to final waypoint ({err_str} rad); '
                    'aborting instead of claiming success.'
                )
                result.error_code = (
                    FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                )
                goal_handle.abort()
                return result

            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            goal_handle.succeed()
            return result

        def _execute_gripper(self, goal_handle):
            target = max(0.0, min(0.04, float(goal_handle.request.command.position)))
            with self._lock:
                self._cmd_pos['virtual_gripper_joint'] = target
                self._cmd_pos['virtual_gripper_right_joint'] = target
                label = self._active_target_label

            # Wait for fingers to physically close/open in Gazebo (sim-clock aware).
            wait_end = self._now_sec() + self.gripper_settle_sec
            while self._now_sec() < wait_end:
                time.sleep(0.01)

            if target <= self.gripper_close_threshold:
                with self._lock:
                    pos_src = self._gz_pos if self._gz_received else self._cmd_pos
                    joints = tuple(pos_src[j] for j in ARM_JOINTS)
                    poses = dict(self._model_poses)
                tcp = forward_kinematics_4dof(
                    joints, self.arm_geom
                )  # type: ignore[arg-type]
                tx, ty, tz, _ = tcp
                preferred = map_label_to_model(label, self.graspable_models)

                if poses:
                    matched, info = evaluate_grasp_capture(
                        (tx, ty, tz),
                        poses,
                        self.graspable_models,
                        xy_tol_m=self.grasp_xy_tol,
                        z_tol_m=self.grasp_z_tol,
                        preferred_model=preferred,
                    )
                else:
                    # A label match without object poses is not proof of a grasp (R10).
                    matched = None
                    info = {
                        'attached': False,
                        'verified': False,
                        'model': preferred or '',
                        'reason': 'pose_topic_unavailable_no_attach',
                        'error_mm': -1.0,
                    }

                if matched is not None and matched in self._attach_pubs:
                    self._attach_pubs[matched].publish(Empty())
                    self._attached_model = matched
                    self.get_logger().info(
                        f'GRASP VERIFIED & ATTACHED: {matched} '
                        f'(err={info.get("error_mm")} mm, '
                        f'dxy={info.get("d_xy_mm")} mm, dz={info.get("d_z_mm")} mm)'
                    )
                else:
                    self.get_logger().warn(
                        f'GRASP NOT ATTACHED: '
                        f'{info.get("reason", "no object within jaw envelope")} '
                        f'(nearest={info.get("nearest_model")}, '
                        f'dxy={info.get("d_xy_mm")} mm, dz={info.get("d_z_mm")} mm)'
                    )

                res_msg = String()
                res_msg.data = json.dumps(info)
                self._grasp_res_pub.publish(res_msg)
            else:
                if self._attached_model and self._attached_model in self._detach_pubs:
                    self._detach_pubs[self._attached_model].publish(Empty())
                    self.get_logger().info(
                        f'Detached Gazebo grasp object: {self._attached_model}'
                    )
                    self._attached_model = None
                else:
                    for pub in self._detach_pubs.values():
                        pub.publish(Empty())

            result = GripperCommand.Result()
            result.position = target
            result.reached_goal = True
            goal_handle.succeed()
            return result

    rclpy.init()
    node = ArmGazeboBridge()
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
