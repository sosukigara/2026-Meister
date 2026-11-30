#!/usr/bin/env python3
"""Unit and closed-loop geometric tests for the eye-in-hand auto-grasp stack."""

import math
import os
import sys
import unittest

SCRIPTS_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'scripts')
)
sys.path.insert(0, SCRIPTS_DIR)

from arm_gazebo_bridge import (  # noqa: E402
    evaluate_grasp_capture,
    map_label_to_model,
    resolve_gz_pose_model,
)
from arm_ik_4dof import (  # noqa: E402
    ArmGeometry,
    forward_kinematics_4dof,
    forward_kinematics_4dof_batch,
    jacobian_4dof,
)
import cv2  # noqa: E402
from eye_in_hand_kinematics import (  # noqa: E402
    is_detection_clean,
    pixel_to_base_3d,
    pixels_to_base_3d_batch,
    project_base_3d_to_pixel,
)
from grasp_core import (  # noqa: E402
    build_grasp_plan,
    CameraConfig,
    DetectionItem,
    GraspConfig,
    JointStateInterpolator,
    pixel_to_arm_base_3d,
    resolve_target_grasp_z,
    select_grasp_candidate,
    StabilityGate,
    TargetPoseEstimator,
)
from grasp_visualizer import (  # noqa: E402
    compute_camera_frustum_corners,
    sample_joint_trajectory_tcp,
)
import numpy as np  # noqa: E402
from sim_target_detector import detect_color_targets, draw_detections  # noqa: E402


class EyeInHandGraspTests(unittest.TestCase):
    """Verify IK, projection, strict grasp check, fusion, mission, and RViz helpers."""

    def setUp(self) -> None:
        self.geom = ArmGeometry()
        self.cfg = GraspConfig()
        self.cam = CameraConfig()
        self.intr = self.cam.to_intrinsics()
        self.mount = self.cam.to_mount()

    def test_all_three_workbench_objects_visible_and_reachable(self) -> None:
        """All 3 objects with individual grasp_z project into FOV and solve full IK."""
        objects = {
            'grasp_red_can': (0.26, 0.00, resolve_target_grasp_z('grasp_red_can', 0.045)),
            'grasp_green_bottle': (
                0.24, -0.095, resolve_target_grasp_z('grasp_green_bottle', 0.045)
            ),
            'grasp_orange_box': (
                0.23, 0.095, resolve_target_grasp_z('grasp_orange_box', 0.045)
            ),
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

            plan = build_grasp_plan(recovered, self.cfg, self.geom, mount=self.mount)
            self.assertIsNotNone(plan, f'{name} grasp plan unreachable')
            assert plan is not None
            self.assertIsNotNone(plan.inspect_joints, f'{name} inspect pose unreachable')
            assert plan.inspect_joints is not None

            fx, fy, fz, _ = forward_kinematics_4dof(plan.grasp_joints, self.geom)
            self.assertAlmostEqual(fx, pt[0], places=3)
            self.assertAlmostEqual(fy, pt[1], places=3)
            self.assertAlmostEqual(fz, pt[2], places=3)

            # Camera-centered inspect hover puts target right at optical center (320, 240).
            uv_insp = project_base_3d_to_pixel(
                pt, plan.inspect_joints, self.intr, self.geom, self.mount
            )
            self.assertIsNotNone(uv_insp)
            assert uv_insp is not None
            self.assertAlmostEqual(uv_insp[0], self.intr.cx, delta=1.5)
            self.assertAlmostEqual(uv_insp[1], self.intr.cy, delta=1.5)

            re_pt = pixel_to_base_3d(
                uv_insp[0], uv_insp[1], plan.inspect_joints, pt[2],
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
            'grasp_orange_box': (0.23, 0.095, 0.032),
        }
        matched, info = evaluate_grasp_capture((0.268, 0.005, 0.050), poses)
        self.assertEqual(matched, 'grasp_red_can')
        self.assertTrue(info['attached'])
        self.assertLess(float(info['error_mm']), 15.0)

        matched_miss, info_miss = evaluate_grasp_capture((0.18, 0.00, 0.045), poses)
        self.assertIsNone(matched_miss)
        self.assertFalse(info_miss['attached'])
        self.assertEqual(info_miss['reason'], 'out_of_jaw_envelope')

        matched_high, info_high = evaluate_grasp_capture((0.26, 0.00, 0.165), poses)
        self.assertIsNone(matched_high)
        self.assertFalse(info_high['attached'])

    def test_resolve_gz_pose_model_scoped_names(self) -> None:
        """Gazebo pose frame matching accepts exact, '::', and '/' scoped names."""
        self.assertEqual(resolve_gz_pose_model('grasp_red_can'), 'grasp_red_can')
        self.assertEqual(resolve_gz_pose_model('grasp_red_can::body'), 'grasp_red_can')
        self.assertEqual(
            resolve_gz_pose_model('arm_grasp_world/grasp_green_bottle'),
            'grasp_green_bottle',
        )
        self.assertIsNone(resolve_gz_pose_model(''))
        self.assertIsNone(resolve_gz_pose_model('workspace_mat'))

    def test_sequential_three_object_selection_and_strict_lock(self) -> None:
        """Excluding picked labels steps cleanly and require_preferred blocks hijacking."""
        dets = [
            DetectionItem('grasp_red_can', 'bottle', 0.92, 320.0, 240.0, 48.0, 72.0),
            DetectionItem('grasp_green_bottle', 'bottle', 0.88, 460.0, 230.0, 44.0, 80.0),
            DetectionItem('grasp_orange_box', 'book', 0.85, 180.0, 250.0, 46.0, 64.0),
        ]
        classes = ['grasp_red_can', 'grasp_green_bottle', 'grasp_orange_box']
        picked = set()
        order = []
        for _ in range(3):
            cand = select_grasp_candidate(dets, classes, exclude_labels=picked)
            self.assertIsNotNone(cand)
            assert cand is not None
            order.append(cand.label)
            picked.add(cand.label)
        self.assertEqual(order, ['grasp_red_can', 'grasp_green_bottle', 'grasp_orange_box'])
        self.assertIsNone(select_grasp_candidate(dets, classes, exclude_labels=picked))

        # When preferred_label is occluded, require_preferred=True must return None.
        occluded_dets = [dets[1], dets[2]]
        locked = select_grasp_candidate(
            occluded_dets,
            classes,
            preferred_label='grasp_red_can',
            require_preferred=True,
        )
        self.assertIsNone(locked)

    def test_huber_pose_estimator_rejects_occlusion_outliers(self) -> None:
        """Huber-IRLS multi-frame estimator stays within 1.5 mm despite 70 mm outliers."""
        est = TargetPoseEstimator(window_size=10, huber_delta_m=0.008, outlier_gate_m=0.045)
        for dx, dy in ((0.001, -0.001), (-0.001, 0.001), (0.0, 0.0), (0.0005, 0.0005)):
            est.add_observation('grasp_red_can', (0.26 + dx, 0.0 + dy, 0.045), weight=1.0)
        # Inject severe occlusion jump with low border/clip weight.
        est.add_observation('grasp_red_can', (0.20, 0.06, 0.045), weight=0.1)
        pred = est.estimate('grasp_red_can')
        self.assertIsNotNone(pred)
        assert pred is not None
        err_mm = math.hypot(pred[0] - 0.26, pred[1] - 0.0) * 1000.0
        self.assertLess(err_mm, 1.5)

    def test_joint_state_interpolator(self) -> None:
        """Linear interpolation recovers exact midpoint joint state and handles reset."""
        interp = JointStateInterpolator(max_samples=16)
        interp.push(10.0, (0.0, 0.0, 1.0, 1.0))
        interp.push(11.0, (1.0, 0.2, 2.0, 1.4))
        q = interp.lookup(10.5, (0.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(q[0], 0.5, places=6)
        self.assertAlmostEqual(q[1], 0.1, places=6)
        self.assertAlmostEqual(q[2], 1.5, places=6)
        self.assertAlmostEqual(q[3], 1.2, places=6)

    def test_vectorized_fk_batch_projection_and_jacobian(self) -> None:
        """Batch FK/projection match scalar implementations and Jacobian matches FD."""
        qs = [
            self.cfg.look_floor_joints,
            self.cfg.drop_joints,
            self.cfg.stow_joints,
        ]
        batch_fk = forward_kinematics_4dof_batch(np.array(qs), self.geom)
        for idx, q in enumerate(qs):
            sx, sy, sz, sp = forward_kinematics_4dof(q, self.geom)
            self.assertAlmostEqual(float(batch_fk[idx, 0]), sx, places=9)
            self.assertAlmostEqual(float(batch_fk[idx, 1]), sy, places=9)
            self.assertAlmostEqual(float(batch_fk[idx, 2]), sz, places=9)
            self.assertAlmostEqual(float(batch_fk[idx, 3]), sp, places=9)

        uvs = np.array([[320.0, 240.0], [180.0, 310.0], [490.0, 290.0]])
        pts, valid = pixels_to_base_3d_batch(
            uvs, self.cfg.look_floor_joints, 0.045, self.intr, self.geom, self.mount
        )
        for idx in range(len(uvs)):
            self.assertTrue(bool(valid[idx]))
            sp = pixel_to_base_3d(
                float(uvs[idx, 0]),
                float(uvs[idx, 1]),
                self.cfg.look_floor_joints,
                0.045,
                self.intr,
                self.geom,
                self.mount,
            )
            assert sp is not None
            self.assertAlmostEqual(float(pts[idx, 0]), sp[0], places=9)
            self.assertAlmostEqual(float(pts[idx, 1]), sp[1], places=9)

        q0 = self.cfg.drop_joints
        jac = jacobian_4dof(q0, self.geom)
        eps = 1e-6
        for col in range(4):
            qp = list(q0)
            qm = list(q0)
            qp[col] += eps
            qm[col] -= eps
            fp = forward_kinematics_4dof(tuple(qp), self.geom)[:3]  # type: ignore[arg-type]
            fm = forward_kinematics_4dof(tuple(qm), self.geom)[:3]  # type: ignore[arg-type]
            for row in range(3):
                fd = (fp[row] - fm[row]) / (2.0 * eps)
                self.assertAlmostEqual(float(jac[row, col]), fd, places=5)

    def test_rviz_frustum_and_trajectory_sampling(self) -> None:
        """Frustum corners and sampled trajectory are both usable in RViz."""
        p_cam, corners = compute_camera_frustum_corners(
            self.cfg.look_floor_joints, 0.045, self.intr, self.geom, self.mount
        )
        self.assertEqual(len(corners), 4)
        self.assertGreater(p_cam[2], 0.25)

        plan = build_grasp_plan((0.26, 0.0, 0.045), self.cfg, self.geom)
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

    def test_color_detector_merges_banded_and_striped_targets(self) -> None:
        """Color detector merges striped/banded halves without centroid bias."""
        img = np.full((480, 640, 3), (60, 62, 66), dtype=np.uint8)
        # Red can with off-center white band (true center x=320, y=250).
        cv2.rectangle(img, (290, 210), (350, 290), (20, 20, 225), -1)
        cv2.rectangle(img, (290, 235), (350, 250), (240, 240, 245), -1)
        # Green bottle.
        cv2.rectangle(img, (440, 200), (490, 285), (30, 205, 35), -1)
        # Orange box with dark center tape band (true center x=170, y=250).
        cv2.rectangle(img, (147, 218), (193, 282), (15, 130, 245), -1)
        cv2.rectangle(img, (147, 246), (193, 254), (40, 40, 45), -1)

        dets = detect_color_targets(img)
        by_lbl = {d.label: d for d in dets}
        self.assertEqual(
            set(by_lbl.keys()),
            {'grasp_red_can', 'grasp_green_bottle', 'grasp_orange_box'},
        )
        self.assertAlmostEqual(by_lbl['grasp_red_can'].cy, 250.0, delta=3.0)
        self.assertAlmostEqual(by_lbl['grasp_orange_box'].cy, 250.0, delta=3.0)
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

    def test_detection_clean_gating(self) -> None:
        """Border-clipped and occlusion-sliver detections are flagged unclean."""
        self.assertTrue(is_detection_clean(320.0, 240.0, 60.0, 80.0))
        self.assertFalse(is_detection_clean(420.0, 460.0, 100.0, 50.0))  # bottom edge clip
        self.assertFalse(is_detection_clean(300.0, 240.0, 120.0, 30.0))  # sliver occlusion

    def test_stability_gate(self) -> None:
        """Gate locks only after N consistent frames."""
        gate = StabilityGate(required_frames=3, max_pixel_jump=20.0)
        det = DetectionItem('grasp_red_can', 'bottle', 0.88, 320.0, 240.0, 50.0, 70.0)
        self.assertEqual(gate.update(det), (False, 1))
        self.assertEqual(gate.update(det), (False, 2))
        self.assertEqual(gate.update(det), (True, 3))


    def test_camera_lens_clears_near_clip_and_rviz_60fps(self) -> None:
        """Verify URDF camera near clip clears lens_glass and RViz configs use 60 fps."""
        import re

        repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
        urdf_path = os.path.join(
            repo_root, 'src', 'umeonigiri_description', 'urdf', 'virtual_arm.urdf.xacro'
        )
        with open(urdf_path, encoding='utf-8') as f:
            urdf = f.read()
        near_m = re.search(r'<near>([0-9.]+)</near>', urdf)
        self.assertIsNotNone(near_m)
        assert near_m is not None
        near_val = float(near_m.group(1))
        lens_m = re.search(
            r'<origin xyz="([0-9.eE+-]+) 0\.0 0\.0"[^/]*/>\s*'
            r'<geometry><cylinder radius="[0-9.]+" length="([0-9.]+)"/></geometry>\s*'
            r'<material name="lens_glass"/>',
            urdf,
        )
        self.assertIsNotNone(lens_m)
        assert lens_m is not None
        lens_x_max = float(lens_m.group(1)) + float(lens_m.group(2)) * 0.5
        self.assertGreater(near_val, lens_x_max + 0.002)

        for rviz_name in ('auto_grasp.rviz', 'moveit.rviz'):
            rviz_path = os.path.join(os.path.dirname(__file__), '..', 'config', rviz_name)
            with open(rviz_path, encoding='utf-8') as f:
                rviz_txt = f.read()
            self.assertIn('Frame Rate: 60', rviz_txt, f'{rviz_name} must be 60 fps')

        sdf_path = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'arm_grasp_world.sdf')
        with open(sdf_path, encoding='utf-8') as f:
            sdf_txt = f.read()
        for model in ('grasp_red_can', 'grasp_green_bottle', 'grasp_orange_box'):
            self.assertIn(f'<topic>/gz/model/{model}/pose</topic>', sdf_txt)

    def test_subpixel_color_detector_and_fast_interpolator(self) -> None:
        """Coarse-to-fine ROI detector achieves <0.5 px centroid error and fast interp matches."""
        img = np.full((480, 640, 3), (60, 62, 66), dtype=np.uint8)
        cv2.rectangle(img, (148, 219), (194, 283), (15, 130, 245), -1)
        cv2.rectangle(img, (148, 247), (194, 255), (40, 40, 45), -1)
        dets = detect_color_targets(img, downsample=2)
        self.assertEqual(len(dets), 1)
        self.assertAlmostEqual(dets[0].cx, 171.0, delta=0.5)
        self.assertAlmostEqual(dets[0].cy, 251.0, delta=0.5)

        interp = JointStateInterpolator(max_samples=256)
        for k in range(100):
            t = float(k) * 0.01
            interp.push(t, (t, 2.0 * t, -t, 0.5 * t))
        for query_t in (0.005, 0.423, 0.967, 0.985):
            q = interp.lookup(query_t, (0.0, 0.0, 0.0, 0.0))
            self.assertAlmostEqual(q[0], query_t, places=9)
            self.assertAlmostEqual(q[1], 2.0 * query_t, places=9)
            self.assertAlmostEqual(q[2], -query_t, places=9)
            self.assertAlmostEqual(q[3], 0.5 * query_t, places=9)


if __name__ == '__main__':
    unittest.main()
