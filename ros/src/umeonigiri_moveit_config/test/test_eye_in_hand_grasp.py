#!/usr/bin/env python3
"""Unit and closed-loop geometric tests for the eye-in-hand auto-grasp stack."""

import os
import sys
import unittest

SCRIPTS_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'scripts')
)
sys.path.insert(0, SCRIPTS_DIR)

from arm_gazebo_bridge import map_label_to_model  # noqa: E402
from arm_ik_4dof import ArmGeometry, forward_kinematics_4dof  # noqa: E402
from auto_grasp_node import (  # noqa: E402
    build_grasp_plan,
    CameraConfig,
    DetectionItem,
    GraspConfig,
    pixel_to_arm_base_3d,
    select_grasp_candidate,
    StabilityGate,
)
import cv2  # noqa: E402
from eye_in_hand_kinematics import (  # noqa: E402
    CameraIntrinsics,
    EyeInHandMount,
    pixel_to_base_3d,
    project_base_3d_to_pixel,
)
import numpy as np  # noqa: E402
from sim_target_detector import detect_color_targets  # noqa: E402


class EyeInHandGraspTests(unittest.TestCase):
    """Verify IK, eye-in-hand projection, visual align, and color detection."""

    def setUp(self) -> None:
        self.geom = ArmGeometry()
        self.cfg = GraspConfig()
        self.cam = CameraConfig()
        self.intr = CameraIntrinsics(
            width=self.cam.width, height=self.cam.height, hfov_rad=self.cam.hfov_rad
        )
        self.mount = EyeInHandMount(
            xyz_wrist=self.cam.wrist_xyz, rpy_wrist=self.cam.wrist_rpy
        )

    def test_all_workbench_objects_visible_and_reachable(self) -> None:
        """All 3 Gazebo workbench objects project into look_floor FOV and solve IK."""
        objects = {
            'grasp_red_can': (0.26, 0.00, 0.048),
            'grasp_green_bottle': (0.24, -0.095, 0.048),
            'grasp_orange_ball': (0.23, 0.095, 0.048),
        }
        q_look = self.cfg.look_floor_joints
        for name, pt in objects.items():
            uv = project_base_3d_to_pixel(pt, q_look, self.intr, self.geom, self.mount)
            self.assertIsNotNone(uv, f'{name} not in front of camera at look_floor')
            assert uv is not None
            u, v = uv
            self.assertTrue(
                20.0 <= u <= self.cam.width - 20.0 and 20.0 <= v <= self.cam.height - 20.0,
                f'{name} pixel ({u:.1f}, {v:.1f}) outside FOV',
            )

            recovered = pixel_to_arm_base_3d(
                u,
                v,
                self.cam,
                pt[2],
                self.cfg.workspace_min_r,
                self.cfg.workspace_max_r,
                joints=q_look,
                geom=self.geom,
                clamp_to_workspace=False,
            )
            self.assertIsNotNone(recovered, f'{name} projection rejected')
            assert recovered is not None
            self.assertAlmostEqual(recovered[0], pt[0], places=5)
            self.assertAlmostEqual(recovered[1], pt[1], places=5)

            plan = build_grasp_plan(recovered, self.cfg, self.geom)
            self.assertIsNotNone(plan, f'{name} grasp plan unreachable')
            assert plan is not None

            # Verify FK of grasp joints matches target TCP within 1 mm.
            fx, fy, fz, _ = forward_kinematics_4dof(plan.grasp_joints, self.geom)
            self.assertAlmostEqual(fx, pt[0], places=3)
            self.assertAlmostEqual(fy, pt[1], places=3)
            self.assertAlmostEqual(fz, pt[2], places=3)

            # Verify object is also visible from pre_grasp hover for Stage-2 visual align.
            uv_hover = project_base_3d_to_pixel(
                pt, plan.pre_grasp_joints, self.intr, self.geom, self.mount
            )
            self.assertIsNotNone(uv_hover, f'{name} lost during pre_grasp hover')
            assert uv_hover is not None
            uh, vh = uv_hover
            self.assertTrue(
                20.0 <= uh <= self.cam.width - 20.0 and 20.0 <= vh <= self.cam.height - 20.0,
                f'{name} hover pixel ({uh:.1f}, {vh:.1f}) outside FOV',
            )
            re_pt = pixel_to_base_3d(
                uh, vh, plan.pre_grasp_joints, pt[2], self.intr, self.geom, self.mount
            )
            self.assertIsNotNone(re_pt)
            assert re_pt is not None
            self.assertAlmostEqual(re_pt[0], pt[0], places=5)
            self.assertAlmostEqual(re_pt[1], pt[1], places=5)

    def test_drop_posture_over_basket(self) -> None:
        """drop_joints places TCP above the Gazebo drop_basket at (0.0, 0.26)."""
        x, y, z, _ = forward_kinematics_4dof(self.cfg.drop_joints, self.geom)
        self.assertLess(abs(x), 0.04)
        self.assertTrue(0.20 <= y <= 0.32, f'drop y={y:.3f} outside basket')
        self.assertTrue(0.10 <= z <= 0.25, f'drop z={z:.3f} not above basket')

    def test_unreachable_target_is_rejected(self) -> None:
        """Targets outside workspace_max_r must return None instead of clamping."""
        far_pt = (0.75, 0.0, 0.048)
        uv = project_base_3d_to_pixel(
            far_pt, self.cfg.look_floor_joints, self.intr, self.geom, self.mount
        )
        if uv is not None:
            res = pixel_to_arm_base_3d(
                uv[0],
                uv[1],
                self.cam,
                0.048,
                self.cfg.workspace_min_r,
                self.cfg.workspace_max_r,
                joints=self.cfg.look_floor_joints,
                geom=self.geom,
                clamp_to_workspace=False,
            )
            self.assertIsNone(res)

    def test_color_detector_and_model_mapping(self) -> None:
        """Synthetic BGR frame with red/green/orange targets detects all 3 cleanly."""
        img = np.full((480, 640, 3), (60, 62, 66), dtype=np.uint8)
        cv2.rectangle(img, (290, 210), (350, 290), (20, 20, 225), -1)   # red can
        cv2.rectangle(img, (440, 200), (490, 285), (30, 205, 35), -1)   # green bottle
        cv2.circle(img, (170, 250), 28, (15, 130, 245), -1)             # orange ball

        dets = detect_color_targets(img)
        labels = {d.label for d in dets}
        self.assertEqual(
            labels, {'grasp_red_can', 'grasp_green_bottle', 'grasp_orange_ball'}
        )
        for d in dets:
            self.assertEqual(map_label_to_model(d.label), d.label)

    def test_stability_gate_and_selector(self) -> None:
        """Stability gate locks only after N consistent frames."""
        gate = StabilityGate(required_frames=3, max_pixel_jump=20.0)
        det = DetectionItem('grasp_red_can', 'bottle', 0.88, 320.0, 240.0, 50.0, 70.0)
        sel = select_grasp_candidate([det], ['grasp_red_can', 'bottle'])
        self.assertEqual(sel, det)
        self.assertEqual(gate.update(det), (False, 1))
        self.assertEqual(gate.update(det), (False, 2))
        self.assertEqual(gate.update(det), (True, 3))


if __name__ == '__main__':
    unittest.main()
