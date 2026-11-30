#!/usr/bin/env python3
"""Bridge MoveIt 2 trajectory/gripper actions to Gazebo Harmonic joint plugins."""

import os
import sys
import threading
import time
from typing import Dict, List, Optional, Sequence

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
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
    'grasp_orange_ball',
)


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
        ('orange ball', 'grasp_orange_ball'),
    )
    for token, model in keyword_map:
        if token in key and model in known_models:
            return model
    return None


def _run_ros_node() -> None:
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    import rclpy
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Empty, Float64, String

    class ArmGazeboBridge(Node):
        """Expose MoveIt action servers backed by Gazebo JointPositionController."""

        def __init__(self) -> None:
            """Set up Gazebo command publishers, joint state relay, and action servers."""
            super().__init__('arm_gazebo_bridge')
            self._cb_group = ReentrantCallbackGroup()
            self._lock = threading.Lock()
            self.rate_hz = float(self.declare_parameter('control_rate_hz', 50.0).value)
            self.graspable_models = list(
                self.declare_parameter(
                    'graspable_models', list(DEFAULT_GRASPABLE_MODELS)
                ).value
            )
            self.gripper_close_threshold = float(
                self.declare_parameter('gripper_close_threshold_m', 0.015).value
            )
            self.settle_timeout_sec = float(
                self.declare_parameter('settle_timeout_sec', 0.6).value
            )

            self._cmd_pos: Dict[str, float] = {j: 0.0 for j in ARM_JOINTS + GRIPPER_JOINTS}
            self._cmd_pos['virtual_gripper_joint'] = 0.04
            self._cmd_pos['virtual_gripper_right_joint'] = 0.04
            self._gz_pos: Dict[str, float] = dict(self._cmd_pos)
            self._gz_vel: Dict[str, float] = {j: 0.0 for j in ARM_JOINTS + GRIPPER_JOINTS}
            self._gz_received = False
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
            self.create_subscription(
                JointState,
                '/gz/arm/joint_states',
                self._on_gz_joint_states,
                10,
                callback_group=self._cb_group,
            )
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
                f'models={self.graspable_models})'
            )

        def _on_gz_joint_states(self, msg: JointState) -> None:
            with self._lock:
                for idx, name in enumerate(msg.name):
                    if name in self._gz_pos and idx < len(msg.position):
                        self._gz_pos[name] = float(msg.position[idx])
                        if idx < len(msg.velocity):
                            self._gz_vel[name] = float(msg.velocity[idx])
                self._gz_received = True

        def _on_active_target(self, msg: String) -> None:
            with self._lock:
                self._active_target_label = msg.data.strip()

        def _publish_loop(self) -> None:
            with self._lock:
                cmd_copy = dict(self._cmd_pos)
                pos_src = self._gz_pos if self._gz_received else self._cmd_pos
                vel_copy = dict(self._gz_vel)
                pos_copy = dict(pos_src)

            for name, val in cmd_copy.items():
                msg = Float64()
                msg.data = float(val)
                self._cmd_pubs[name].publish(msg)

            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(ARM_JOINTS + GRIPPER_JOINTS)
            js.position = [pos_copy[j] for j in js.name]
            js.velocity = [vel_copy[j] for j in js.name]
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
            start = time.monotonic()

            while True:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    return result

                elapsed = time.monotonic() - start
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

            settle_deadline = time.monotonic() + self.settle_timeout_sec
            final_target = positions[-1]
            converged = False
            while time.monotonic() < settle_deadline:
                with self._lock:
                    err = max(
                        abs(self._gz_pos[j] - target)
                        for j, target in zip(ARM_JOINTS, final_target)
                    )
                if err < 0.03:
                    converged = True
                    break
                time.sleep(0.02)

            if not converged:
                self.get_logger().error(
                    'Gazebo joints did not converge to the final waypoint; '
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

            # Wait briefly for fingers to travel before toggling DetachableJoint.
            time.sleep(0.35)

            if target <= self.gripper_close_threshold:
                model = map_label_to_model(label, self.graspable_models)
                if model is not None and model in self._attach_pubs:
                    self._attach_pubs[model].publish(Empty())
                    self._attached_model = model
                    self.get_logger().info(f'Attached Gazebo grasp object: {model}')
            else:
                if self._attached_model and self._attached_model in self._detach_pubs:
                    self._detach_pubs[self._attached_model].publish(Empty())
                    self.get_logger().info(
                        f'Detached Gazebo grasp object: {self._attached_model}'
                    )
                    self._attached_model = None
                else:
                    # Ensure all models are detached when opening on reset.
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
