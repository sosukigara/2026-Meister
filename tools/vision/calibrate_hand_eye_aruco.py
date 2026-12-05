#!/usr/bin/env python3
"""Automatic 1-marker ArUco eye-in-hand calibration for 2026-Meister (4-DOF arm).

Place a single ArUco marker (DICT_4X4_50, ID=0) flat on the floor/table, move the arm
to 5+ distinct poses keeping the marker visible, press Enter at each pose, and this
script solves camera_wrist_xyz & camera_wrist_rpy via OpenCV calibrateHandEye (Tsai)
and prints copy-pasteable YAML for auto_grasp_real.yaml.
"""
import argparse
import math
import sys
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState


# Verified CAD 4-DOF arm link lengths [m] from virtual_arm.urdf.xacro
Z0, L1, L2 = 0.1310, 0.2860, 0.2805
JOINT_NAMES = ("virtual_joint1", "virtual_joint2", "virtual_joint3", "virtual_joint4")


def wrist_pose_in_base(q):
    q1, q2, q3, q4 = q
    q23 = q2 + q3
    q234 = q23 + q4
    c1, s1 = math.cos(q1), math.sin(q1)
    cp, sp = math.cos(q234), math.sin(q234)
    rw = L1 * math.sin(q2) + L2 * math.sin(q23)
    zw = Z0 + L1 * math.cos(q2) + L2 * math.cos(q23)
    t = np.array([[rw * c1], [rw * s1], [zw]], dtype=np.float64)
    R = np.array([
        [c1 * cp, -s1, c1 * sp],
        [s1 * cp, c1, s1 * sp],
        [-sp, 0.0, cp],
    ], dtype=np.float64)
    return R, t


def rot_to_rpy(R):
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


class HandEyeCollector(Node):
    def __init__(self, image_topic: str):
        super().__init__("hand_eye_aruco_calibrator")
        self.latest_bgr = None
        self.latest_q = None
        self.create_subscription(Image, image_topic, self._on_img, 5)
        self.create_subscription(JointState, "/joint_states", self._on_js, 20)

    def _on_img(self, msg: Image):
        if msg.encoding not in ("bgr8", "rgb8"):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        self.latest_bgr = arr.copy() if msg.encoding == "bgr8" else cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)

    def _on_js(self, msg: JointState):
        vals = {}
        for name, pos in zip(msg.name, msg.position):
            if name in JOINT_NAMES:
                vals[name] = pos
        if len(vals) == 4:
            self.latest_q = [vals[n] for n in JOINT_NAMES]


def main():
    parser = argparse.ArgumentParser(description="1-marker ArUco eye-in-hand calibration")
    parser.add_argument("--image-topic", default="/arm_camera/image_raw")
    parser.add_argument("--marker-size-m", type=float, default=0.050, help="ArUco marker side length [m]")
    parser.add_argument("--hfov-rad", type=float, default=1.4338, help="Camera horizontal FoV [rad]")
    parser.add_argument("--samples", type=int, default=6, help="Number of arm poses to capture")
    args = parser.parse_args()

    rclpy.init()
    node = HandEyeCollector(args.image_topic)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())

    R_base2wrist, t_base2wrist = [], []
    R_target2cam, t_target2cam = [], []
    half = args.marker_size_m * 0.5
    obj_pts = np.array([
        [-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]
    ], dtype=np.float64)

    print(f"Place a {args.marker_size_m*1000:.1f} mm DICT_4X4_50 ArUco marker on the floor.")
    while len(R_base2wrist) < args.samples:
        input(f"[{len(R_base2wrist)+1}/{args.samples}] Move arm to a distinct pose seeing the marker and press Enter...")
        for _ in range(15):
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.latest_bgr is None or node.latest_q is None:
            print("  Waiting for /arm_camera/image_raw and /joint_states...")
            continue
        h, w = node.latest_bgr.shape[:2]
        fx = w / (2.0 * math.tan(args.hfov_rad * 0.5))
        K = np.array([[fx, 0.0, (w - 1) * 0.5], [0.0, fx, (h - 1) * 0.5], [0.0, 0.0, 1.0]])
        corners, ids, _ = detector.detectMarkers(node.latest_bgr)
        if ids is None or len(corners) == 0:
            print("  Marker not detected. Adjust arm pose and retry.")
            continue
        ok, rvec, tvec = cv2.solvePnP(obj_pts, corners[0].reshape(4, 2), K, np.zeros(5))
        if not ok:
            print("  solvePnP failed; retry.")
            continue
        R_tc, _ = cv2.Rodrigues(rvec)
        R_bw, t_bw = wrist_pose_in_base(node.latest_q)
        R_base2wrist.append(R_bw)
        t_base2wrist.append(t_bw)
        R_target2cam.append(R_tc)
        t_target2cam.append(tvec.reshape(3, 1))
        print(f"  Captured sample {len(R_base2wrist)} (marker z={tvec[2,0]:.3f} m)")

    R_cam2wrist, t_cam2wrist = cv2.calibrateHandEye(
        R_base2wrist, t_base2wrist, R_target2cam, t_target2cam, method=cv2.CALIB_HAND_EYE_TSAI
    )
    # Convert optical frame (+Z forward, +X right, +Y down) back to camera_link (+X forward, +Z up)
    R_cam_opt = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    R_wrist_cam = R_cam2wrist @ R_cam_opt.T
    roll, pitch, yaw = rot_to_rpy(R_wrist_cam)
    xyz = t_cam2wrist.ravel()
    print("\n=== Paste into auto_grasp_real.yaml ===")
    print(f"camera_wrist_xyz: [{xyz[0]:.4f}, {xyz[1]:.4f}, {xyz[2]:.4f}]")
    print(f"camera_wrist_rpy: [{roll:.5f}, {pitch:.5f}, {yaw:.5f}]")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
