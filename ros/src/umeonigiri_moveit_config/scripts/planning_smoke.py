#!/usr/bin/env python3
"""Smoke test requesting a MoveGroup plan and execution on virtual_arm."""

import sys
import time
from typing import Dict, Optional

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

TARGET: Dict[str, float] = {
    'virtual_joint1': 0.4,
    'virtual_joint2': -0.5,
    'virtual_joint3': 0.6,
    'virtual_joint4': 0.2,
}
SUCCESS = 1
POSITION_TOLERANCE = 0.02


class SmokeClient(Node):
    """Minimal MoveGroup action client verifying trajectory execution."""

    def __init__(self) -> None:
        """Create MoveGroup action client and joint_states subscription."""
        super().__init__('virtual_arm_planning_smoke')
        self.plan_client = ActionClient(self, MoveGroup, '/move_action')
        self.latest_joint_state: Optional[JointState] = None
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)

    def _on_joint_state(self, msg: JointState) -> None:
        self.latest_joint_state = msg

    def wait_for_server(self, timeout_s: float) -> bool:
        """Wait for /move_action server until timeout_s elapses."""
        deadline = time.monotonic() + timeout_s
        while not self.plan_client.wait_for_server(timeout_sec=1.0):
            if time.monotonic() > deadline:
                return False
        return True

    def request_plan_and_execution(self) -> object:
        """Send a joint-space goal to MoveGroup and wait for result."""
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'virtual_arm'
        request.num_planning_attempts = 5
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 1.0
        request.max_acceleration_scaling_factor = 1.0
        request.start_state.is_diff = True

        constraints = Constraints()
        for name, position in TARGET.items():
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = position
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        request.goal_constraints.append(constraints)

        goal_future = self.plan_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, goal_future, timeout_sec=20.0)
        if goal_future.done() is False or goal_future.result() is None:
            return None
        handle = goal_future.result()
        if not handle.accepted:
            return None

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
        if result_future.done() is False or result_future.result() is None:
            return None
        return result_future.result().result

    def reached_target(self, timeout_s: float) -> bool:
        """Verify latest /joint_states match TARGET within tolerance."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.5)
            state = self.latest_joint_state
            if state is None:
                continue
            positions = dict(zip(state.name, state.position))
            if all(
                abs(positions.get(name, float('nan')) - value) <= POSITION_TOLERANCE
                for name, value in TARGET.items()
            ):
                return True
        return False


def main() -> int:
    """Run planning smoke test and return 0 on success."""
    rclpy.init()
    node = SmokeClient()
    try:
        if not node.wait_for_server(timeout_s=20.0):
            print('SERVER_TIMEOUT', flush=True)
            return 1

        result = node.request_plan_and_execution()
        if result is None or result.error_code.val != SUCCESS:
            code = getattr(getattr(result, 'error_code', None), 'val', None)
            print(f'PLAN_FAILED error_code={code}', flush=True)
            return 1

        trajectory = result.planned_trajectory.joint_trajectory
        print(
            f'PLAN_OK points={len(trajectory.points)} '
            f'duration={trajectory.points[-1].time_from_start.sec:.3f}s',
            flush=True,
        )

        if not node.reached_target(timeout_s=5.0):
            print('JOINT_STATE_MISMATCH', flush=True)
            return 1
        print('EXECUTE_OK joint_states match target', flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
