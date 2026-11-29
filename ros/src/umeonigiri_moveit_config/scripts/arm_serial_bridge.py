#!/usr/bin/env python3
"""MoveIt 2 (FollowJointTrajectory / GripperCommand) と ESP32 (/cmd_arm_joint, /cmd_gripper)
を 50 Hz 補間でつなぐ軽量ブリッジノード。

MoveIt 2 が出した軌道を 50 Hz で補間し、ラジアン -> 0.1 度単位 [0..1800] へ変換して
umeonigiri_serial_bridge へ送出する。ROS 非依存の補間・変換関数は単体テスト可能。
"""
from dataclasses import dataclass
import math
import time
from typing import List, Sequence, Tuple


@dataclass(frozen=True)
class ServoAxisMap:
    center_deg: float = 90.0   # 0 rad 時のサーボ角 [deg]
    sign: float = 1.0          # +1.0 または -1.0（実機取り付け向き反転用）
    min_tenths: int = 0        # 0.0 deg
    max_tenths: int = 1800     # 180.0 deg


def rad_to_servo_tenths(rad: float, axis: ServoAxisMap = ServoAxisMap()) -> int:
    deg = axis.center_deg + axis.sign * math.degrees(rad)
    tenths = int(round(deg * 10.0))
    return max(axis.min_tenths, min(axis.max_tenths, tenths))


def interpolate_trajectory(
    times_s: Sequence[float],
    positions: Sequence[Sequence[float]],
    query_t: float,
) -> List[float]:
    """単調増加する (times_s, positions) を線形補間する。"""
    if not times_s or not positions:
        return []
    if query_t <= times_s[0] or len(times_s) == 1:
        return list(positions[0])
    if query_t >= times_s[-1]:
        return list(positions[-1])

    lo = 0
    hi = len(times_s) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if times_s[mid] <= query_t:
            lo = mid
        else:
            hi = mid

    t0 = times_s[lo]
    t1 = times_s[hi]
    span = t1 - t0
    alpha = 0.0 if span <= 1e-9 else (query_t - t0) / span
    p0 = positions[lo]
    p1 = positions[hi]
    return [p0[i] + alpha * (p1[i] - p0[i]) for i in range(len(p0))]


def gripper_pos_to_cmd(position_m: float, close_threshold_m: float = 0.015) -> int:
    """MoveIt GripperCommand の位置 [m] を ESP32 グリッパ指令 (0=CLOSE, 1=OPEN) へ変換する。"""
    return 0 if position_m <= close_threshold_m else 1


def _run_ros_node() -> None:
    import rclpy
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.node import Node
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Int16MultiArray, UInt8

    class ArmSerialBridge(Node):
        def __init__(self) -> None:
            super().__init__("arm_serial_bridge")
            self.joint_names = [
                "virtual_joint1",
                "virtual_joint2",
                "virtual_joint3",
                "virtual_joint4",
            ]
            self.gripper_joint = "virtual_gripper_joint"
            self.rate_hz = float(self.declare_parameter("control_rate_hz", 50.0).value)
            self.axis_maps = [ServoAxisMap() for _ in range(4)]
            self.current_pos = [0.0, 0.0, 0.0, 0.0]
            self.gripper_pos = 0.0

            self.arm_pub = self.create_publisher(Int16MultiArray, "/cmd_arm_joint", 10)
            self.grip_pub = self.create_publisher(UInt8, "/cmd_gripper", 10)
            self.js_pub = self.create_publisher(JointState, "/joint_states", 10)

            self.arm_server = ActionServer(
                self,
                FollowJointTrajectory,
                "virtual_arm_controller/follow_joint_trajectory",
                execute_callback=self._execute_arm,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
            )
            self.grip_server = ActionServer(
                self,
                GripperCommand,
                "virtual_gripper_controller/gripper_cmd",
                execute_callback=self._execute_gripper,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
            )
            self.create_timer(1.0 / 25.0, self._publish_joint_states)
            self.get_logger().info(
                f"arm_serial_bridge ready ({self.rate_hz:.0f} Hz -> /cmd_arm_joint, /cmd_gripper)"
            )

        def _publish_joint_states(self) -> None:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = self.joint_names + [self.gripper_joint]
            msg.position = self.current_pos + [self.gripper_pos]
            self.js_pub.publish(msg)

        def _send_arm_radians(self, q: Sequence[float]) -> None:
            msg = Int16MultiArray()
            msg.data = [rad_to_servo_tenths(q[i], self.axis_maps[i]) for i in range(4)]
            self.arm_pub.publish(msg)

        def _execute_arm(self, goal_handle) -> FollowJointTrajectory.Result:
            traj = goal_handle.request.trajectory
            name_to_idx = {name: idx for idx, name in enumerate(traj.joint_names)}
            if any(name not in name_to_idx for name in self.joint_names):
                goal_handle.abort()
                res = FollowJointTrajectory.Result()
                res.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
                return res

            order = [name_to_idx[name] for name in self.joint_names]
            times_s = [
                p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                for p in traj.points
            ]
            positions = [[p.positions[i] for i in order] for p in traj.points]
            total_s = times_s[-1] if times_s else 0.0
            dt = 1.0 / max(self.rate_hz, 1.0)
            t0 = time.monotonic()

            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return FollowJointTrajectory.Result()
                elapsed = time.monotonic() - t0
                q = interpolate_trajectory(times_s, positions, elapsed)
                if q:
                    self.current_pos = q
                    self._send_arm_radians(q)
                if elapsed >= total_s:
                    break
                time.sleep(dt)

            goal_handle.succeed()
            res = FollowJointTrajectory.Result()
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            return res

        def _execute_gripper(self, goal_handle) -> GripperCommand.Result:
            target = float(goal_handle.request.command.position)
            cmd = gripper_pos_to_cmd(target)
            msg = UInt8()
            msg.data = cmd
            self.grip_pub.publish(msg)
            self.gripper_pos = target
            goal_handle.succeed()
            res = GripperCommand.Result()
            res.position = target
            res.reached_goal = True
            return res

    rclpy.init()
    node = ArmSerialBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    _run_ros_node()
