#!/usr/bin/env python3
"""Unit and closed-loop geometric tests for the eye-in-hand auto-grasp stack."""

import os
import sys
import unittest

SCRIPTS_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'scripts')
)
sys.path.insert(0, SCRIPTS_DIR)

from arm_gazebo_bridge import evaluate_grasp_capture, map_label_to_model  # noqa: E402
from arm_ik_4dof import ArmGeometry, forward_kinematics_4dof  # noqa: E402
import cv2  # noqa: E402
from eye_in_hand_kinematics import (  # noqa: E402
    CameraIntrinsics,
    EyeInHandMount,
    pixel_to_base_3d,
    project_base_3d_to_pixel,
)
from grasp_core import (  # noqa: E402
    build_grasp_plan,
    CameraConfig,
    DetectionItem,
    GraspConfig,
    pixel_to_arm_base_3d,
    resolve_target_grasp_z,
    select_grasp_candidate,
    StabilityGate,
)
from grasp_visualizer import (  # noqa: E402
    compute_camera_frustum_corners,
    sample_joint_trajectory_tcp,
)
import numpy as np  # noqa: E402
from sim_target_detector import detect_color_targets, draw_detections  # noqa: E402


class EyeInHandGraspTests(unittest.TestCase):
    """Verify IK, projection, strict grasp check, mission and RViz helpers."""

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

    def test_all_three_workbench_objects_visible_and_reachable(self) -> None:
        """All 3 objects with individual grasp_z project into FOV and solve full IK."""
        objects = {
            'grasp_red_can': (0.26, 0.00, resolve_target_grasp_z('grasp_red_can', 0.046)),
            'grasp_green_bottle': (
                0.24, -0.095, resolve_target_grasp_z('grasp_green_bottle', 0.046)
            ),
            'grasp_orange_ball': (0.23, 0.095, resolve_target_grasp_z('grasp_orange_ball', 0.046)),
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

            fx, fy, fz, _ = forward_kinematics_4dof(plan.grasp_joints, self.geom)
            self.assertAlmostEqual(fx, pt[0], places=3)
            self.assertAlmostEqual(fy, pt[1], places=3)
            self.assertAlmostEqual(fz, pt[2], places=3)

            # Verify Stage-2 hover visibility and exact re-projection.
            uv_hover = project_base_3d_to_pixel(
                pt, plan.pre_grasp_joints, self.intr, self.geom, self.mount
            )
            self.assertIsNotNone(uv_hover, f'{name} lost during pre_grasp hover')
            assert uv_hover is not None
            re_pt = pixel_to_base_3d(
                uv_hover[0], uv_hover[1], plan.pre_grasp_joints, pt[2],
                self.intr, self.geom, self.mount,
            )
            self.assertIsNotNone(re_pt)
            assert re_pt is not None
            self.assertAlmostEqual(re_pt[0], pt[0], places=5)
            self.assertAlmostEqual(re_pt[1], pt[1], places=5)

    def test_strict_3d_grasp_capture_verification(self) -> None:
        """Grasp attaches only when TCP is genuinely within jaw capture tolerances."""
        poses = {
            'grasp_red_can': (0.26, 0.00, 0.045),
            'grasp_green_bottle': (0.24, -0.095, 0.050),
            'grasp_orange_ball': (0.23, 0.095, 0.028),
        }
        # Hit within 12 mm -> attached.
        matched, info = evaluate_grasp_capture((0.268, 0.005, 0.050), poses)
        self.assertEqual(matched, 'grasp_red_can')
        self.assertTrue(info['attached'])
        self.assertLess(float(info['error_mm']), 15.0)

        # Miss in XY by 80 mm -> rejected!
        matched_miss, info_miss = evaluate_grasp_capture((0.18, 0.00, 0.045), poses)
        self.assertIsNone(matched_miss)
        self.assertFalse(info_miss['attached'])
        self.assertEqual(info_miss['reason'], 'out_of_jaw_envelope')

        # Miss in Z (hovering 120 mm above) -> rejected!
        matched_high, info_high = evaluate_grasp_capture((0.26, 0.00, 0.165), poses)
        self.assertIsNone(matched_high)
        self.assertFalse(info_high['attached'])

    def test_sequential_three_object_selection(self) -> None:
        """Excluding picked labels steps cleanly through all 3 targets."""
        dets = [
            DetectionItem('grasp_red_can', 'bottle', 0.92, 320.0, 240.0, 48.0, 72.0),
            DetectionItem('grasp_green_bottle', 'bottle', 0.88, 460.0, 230.0, 44.0, 80.0),
            DetectionItem('grasp_orange_ball', 'sports ball', 0.85, 180.0, 250.0, 46.0, 46.0),
        ]
        classes = ['grasp_red_can', 'grasp_green_bottle', 'grasp_orange_ball']
        picked = set()
        order = []
        for _ in range(3):
            cand = select_grasp_candidate(dets, classes, exclude_labels=picked)
            self.assertIsNotNone(cand)
            assert cand is not None
            order.append(cand.label)
            picked.add(cand.label)
        self.assertEqual(order, ['grasp_red_can', 'grasp_green_bottle', 'grasp_orange_ball'])
        self.assertIsNone(select_grasp_candidate(dets, classes, exclude_labels=picked))

    def test_rviz_frustum_and_trajectory_sampling(self) -> None:
        """Frustum corners and sampled trajectory are both usable in RViz."""
        p_cam, corners = compute_camera_frustum_corners(
            self.cfg.look_floor_joints, 0.046, self.intr, self.geom, self.mount
        )
        self.assertEqual(len(corners), 4)
        self.assertGreater(p_cam[2], 0.25)

        plan = build_grasp_plan((0.26, 0.0, 0.046), self.cfg, self.geom)
        self.assertIsNotNone(plan)
        assert plan is not None
        pts = sample_joint_trajectory_tcp(
            [
                self.cfg.look_floor_joints,
                plan.pre_grasp_joints,
                plan.grasp_joints,
                plan.drop_joints,
            ],
            self.geom,
            steps_per_segment=10,
        )
        self.assertEqual(len(pts), 31)

    def test_drop_posture_over_basket(self) -> None:
        """drop_joints places TCP directly above drop_basket at (0.0, 0.26)."""
        x, y, z, _ = forward_kinematics_4dof(self.cfg.drop_joints, self.geom)
        self.assertLess(abs(x), 0.04)
        self.assertTrue(0.20 <= y <= 0.32)
        self.assertTrue(0.10 <= z <= 0.25)

    def test_color_detector_and_hud_render(self) -> None:
        """Color detector finds all 3 targets and HUD overlay renders cleanly."""
        img = np.full((480, 640, 3), (60, 62, 66), dtype=np.uint8)
        cv2.rectangle(img, (290, 210), (350, 290), (20, 20, 225), -1)
        cv2.rectangle(img, (440, 200), (490, 285), (30, 205, 35), -1)
        cv2.circle(img, (170, 250), 28, (15, 130, 245), -1)

        dets = detect_color_targets(img)
        self.assertEqual(
            {d.label for d in dets},
            {'grasp_red_can', 'grasp_green_bottle', 'grasp_orange_ball'},
        )
        for d in dets:
            self.assertEqual(map_label_to_model(d.label), d.label)

        vis = draw_detections(
            img,
            dets,
            source_tag='sim_color',
            telemetry={
                'state': 'VISUAL_ALIGN',
                'target': 'grasp_red_can',
                'picked_count': 1,
                'mission_total': 3,
                'tcp_mm': [260.0, 0.0, 166.0],
                'last_grasp': 'OK grasp_red_can (err 4.2 mm)',
            },
        )
        self.assertEqual(vis.shape, img.shape)

    def test_stability_gate(self) -> None:
        """Gate locks only after N consistent frames."""
        gate = StabilityGate(required_frames=3, max_pixel_jump=20.0)
        det = DetectionItem('grasp_red_can', 'bottle', 0.88, 320.0, 240.0, 50.0, 70.0)
        self.assertEqual(gate.update(det), (False, 1))
        self.assertEqual(gate.update(det), (False, 2))
        self.assertEqual(gate.update(det), (True, 3))


if __name__ == '__main__':
    unittest.main()
