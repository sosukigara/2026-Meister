#!/usr/bin/env python3
"""Color-segmented and YOLO-hybrid target detector with rich HUD overlay."""

from dataclasses import dataclass
import json
import time
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class ColorDetection:
    """2D bounding box detected via HSV color segmentation."""

    label: str
    class_id: str
    score: float
    cx: float
    cy: float
    width: float
    height: float
    area: float


@dataclass(frozen=True)
class ColorProfile:
    """HSV range profile mapped to a Gazebo graspable target label."""

    label: str
    class_id: str
    hsv_ranges: Tuple[Tuple[Tuple[int, int, int], Tuple[int, int, int]], ...]
    bgr_color: Tuple[int, int, int]


DEFAULT_COLOR_PROFILES: Tuple[ColorProfile, ...] = (
    ColorProfile(
        label='grasp_red_can',
        class_id='bottle',
        hsv_ranges=(
            ((0, 110, 70), (8, 255, 255)),
            ((170, 110, 70), (180, 255, 255)),
        ),
        bgr_color=(45, 55, 240),
    ),
    ColorProfile(
        label='grasp_green_bottle',
        class_id='bottle',
        hsv_ranges=(((42, 90, 60), (85, 255, 255)),),
        bgr_color=(55, 220, 80),
    ),
    ColorProfile(
        label='grasp_orange_ball',
        class_id='sports ball',
        hsv_ranges=(((10, 120, 90), (26, 255, 255)),),
        bgr_color=(20, 150, 255),
    ),
)

_MORPH_KERNEL_3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
_HSV_BOUNDS_CACHE: Dict[
    Tuple[Tuple[Tuple[int, int, int], Tuple[int, int, int]], ...],
    Tuple[Tuple[np.ndarray, np.ndarray], ...],
] = {}


def _get_hsv_bounds(
    hsv_ranges: Tuple[Tuple[Tuple[int, int, int], Tuple[int, int, int]], ...],
) -> Tuple[Tuple[np.ndarray, np.ndarray], ...]:
    """Return cached uint8 numpy HSV lower/upper bound arrays."""
    bounds = _HSV_BOUNDS_CACHE.get(hsv_ranges)
    if bounds is None:
        bounds = tuple(
            (np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
            for lo, hi in hsv_ranges
        )
        _HSV_BOUNDS_CACHE[hsv_ranges] = bounds
    return bounds


def _threshold_hsv(
    hsv: np.ndarray,
    bounds: Tuple[Tuple[np.ndarray, np.ndarray], ...],
) -> Optional[np.ndarray]:
    mask = None
    for lo_arr, hi_arr in bounds:
        part = cv2.inRange(hsv, lo_arr, hi_arr)
        mask = part if mask is None else cv2.bitwise_or(mask, part)
    return mask


def _merge_contours(
    contours,
    min_frag_area: float,
) -> Optional[Tuple[float, int, int, int, int, List[np.ndarray]]]:
    scored = []
    for cnt in contours:
        a = float(cv2.contourArea(cnt))
        if a >= min_frag_area:
            x, y, w, h = cv2.boundingRect(cnt)
            scored.append((a, x, y, x + w, y + h, cnt))
    if not scored:
        return None
    scored.sort(key=lambda item: item[0], reverse=True)
    a0, x1, y1, x2, y2, c0 = scored[0]
    merged_area = a0
    merged_cnts = [c0]
    gap_x = max(10.0, (x2 - x1) * 0.45)
    gap_y = max(16.0, max(x2 - x1, y2 - y1) * 0.85)
    for a, bx1, by1, bx2, by2, cnt in scored[1:]:
        if bx1 <= x2 + gap_x and bx2 >= x1 - gap_x and by1 <= y2 + gap_y and by2 >= y1 - gap_y:
            x1 = min(x1, bx1)
            y1 = min(y1, by1)
            x2 = max(x2, bx2)
            y2 = max(y2, by2)
            merged_area += a
            merged_cnts.append(cnt)
    return (merged_area, x1, y1, x2, y2, merged_cnts)


def detect_color_targets(
    bgr_image: np.ndarray,
    profiles: Sequence[ColorProfile] = DEFAULT_COLOR_PROFILES,
    min_area_px: float = 250.0,
    max_area_ratio: float = 0.35,
    downsample: int = 2,
) -> List[ColorDetection]:
    """
    Detect colored graspable objects with coarse-to-fine sub-pixel ROI refinement.

    Runs fast downsampled HSV scan to locate candidate bounding boxes, then refines
    each candidate at full 1x resolution inside its tight ROI so centroids have zero
    downsampling quantization error while preserving high frame rates.
    """
    if bgr_image is None or bgr_image.size == 0:
        return []

    img_h, img_w = bgr_image.shape[:2]
    scale = max(1, int(downsample))
    if scale > 1 and img_w >= 320 and img_h >= 240:
        work = bgr_image[::scale, ::scale]
    else:
        scale = 1
        work = bgr_image

    scale_f = float(scale)
    scale_area = scale_f * scale_f
    min_area_s = min_area_px / scale_area
    max_area_s = float(work.shape[0] * work.shape[1]) * max_area_ratio
    max_area_full = float(img_h * img_w) * max_area_ratio
    hsv = cv2.cvtColor(work, cv2.COLOR_BGR2HSV)

    detections: List[ColorDetection] = []
    for prof in profiles:
        bounds = _get_hsv_bounds(prof.hsv_ranges)
        mask = _threshold_hsv(hsv, bounds)
        if mask is None:
            continue
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _MORPH_KERNEL_3)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _MORPH_KERNEL_3)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue

        coarse = _merge_contours(contours, max(12.0, min_area_s * 0.12))
        if coarse is None:
            continue
        merged_area, x1, y1, x2, y2, merged_cnts = coarse
        if merged_area < min_area_s or merged_area > max_area_s:
            continue

        # Refine at full 1x resolution inside the tight candidate ROI for sub-pixel accuracy.
        if scale > 1:
            pad = 6
            rx1 = max(0, x1 * scale - pad)
            ry1 = max(0, y1 * scale - pad)
            rx2 = min(img_w, x2 * scale + pad)
            ry2 = min(img_h, y2 * scale + pad)
            roi_hsv = cv2.cvtColor(bgr_image[ry1:ry2, rx1:rx2], cv2.COLOR_BGR2HSV)
            roi_mask = _threshold_hsv(roi_hsv, bounds)
            if roi_mask is not None:
                roi_mask = cv2.morphologyEx(roi_mask, cv2.MORPH_OPEN, _MORPH_KERNEL_3)
                roi_mask = cv2.morphologyEx(roi_mask, cv2.MORPH_CLOSE, _MORPH_KERNEL_3)
                roi_cnts, _ = cv2.findContours(
                    roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
                )
                fine = _merge_contours(roi_cnts, max(24.0, min_area_px * 0.10))
                if fine is not None:
                    f_area, fx1, fy1, fx2, fy2, f_cnts = fine
                    if min_area_px <= f_area <= max_area_full:
                        fw = float(fx2 - fx1)
                        fh = float(fy2 - fy1)
                        if len(f_cnts) == 1:
                            moments = cv2.moments(f_cnts[0])
                            if moments['m00'] > 1e-6:
                                cx = rx1 + moments['m10'] / moments['m00']
                                cy = ry1 + moments['m01'] / moments['m00']
                            else:
                                cx = rx1 + fx1 + (fw - 1.0) * 0.5
                                cy = ry1 + fy1 + (fh - 1.0) * 0.5
                        else:
                            cx = rx1 + fx1 + (fw - 1.0) * 0.5
                            cy = ry1 + fy1 + (fh - 1.0) * 0.5
                        fill_ratio = min(1.0, f_area / max(1.0, fw * fh))
                        score = min(0.98, max(0.55, 0.55 + 0.40 * fill_ratio))
                        detections.append(
                            ColorDetection(
                                label=prof.label,
                                class_id=prof.class_id,
                                score=float(score),
                                cx=float(cx),
                                cy=float(cy),
                                width=float(fw),
                                height=float(fh),
                                area=float(f_area),
                            )
                        )
                        continue

        w_s = float(x2 - x1)
        h_s = float(y2 - y1)
        if len(merged_cnts) == 1:
            moments = cv2.moments(merged_cnts[0])
            if moments['m00'] > 1e-6:
                cx_s = moments['m10'] / moments['m00']
                cy_s = moments['m01'] / moments['m00']
            else:
                cx_s = x1 + (w_s - 1.0) * 0.5
                cy_s = y1 + (h_s - 1.0) * 0.5
        else:
            cx_s = x1 + (w_s - 1.0) * 0.5
            cy_s = y1 + (h_s - 1.0) * 0.5

        fill_ratio = min(1.0, merged_area / max(1.0, w_s * h_s))
        score = min(0.98, max(0.55, 0.55 + 0.40 * fill_ratio))
        detections.append(
            ColorDetection(
                label=prof.label,
                class_id=prof.class_id,
                score=float(score),
                cx=float(cx_s * scale_f),
                cy=float(cy_s * scale_f),
                width=float(w_s * scale_f),
                height=float(h_s * scale_f),
                area=float(merged_area * scale_area),
            )
        )

    detections.sort(key=lambda d: d.area, reverse=True)
    return detections


def draw_detections(
    bgr_image: np.ndarray,
    detections: Sequence[ColorDetection],
    source_tag: str = 'sim_color',
    telemetry: Optional[Dict[str, object]] = None,
) -> np.ndarray:
    """Draw bounding boxes, pixel-offset vectors, optical reticle, and telemetry HUD."""
    out = bgr_image.copy()
    h, w = out.shape[:2]
    cx0, cy0 = w // 2, h // 2

    # Mark the image center so pixel-offset captions stay interpretable as arm-frame errors.
    cv2.circle(out, (cx0, cy0), 18, (180, 195, 210), 1, cv2.LINE_AA)
    cv2.line(out, (cx0 - 26, cy0), (cx0 + 26, cy0), (200, 215, 230), 1)
    cv2.line(out, (cx0, cy0 - 26), (cx0, cy0 + 26), (200, 215, 230), 1)

    color_lookup = {p.label: p.bgr_color for p in DEFAULT_COLOR_PROFILES}
    active_label = str(telemetry.get('target', '')) if telemetry else ''

    for det in detections:
        color = color_lookup.get(det.label, (0, 230, 230))
        is_active = bool(active_label and det.label == active_label)
        thickness = 3 if is_active else 2
        x1 = int(det.cx - det.width * 0.5)
        y1 = int(det.cy - det.height * 0.5)
        x2 = int(det.cx + det.width * 0.5)
        y2 = int(det.cy + det.height * 0.5)
        cv2.rectangle(out, (x1, y1), (x2, y2), color, thickness)
        cv2.circle(out, (int(det.cx), int(det.cy)), 4, color, -1)

        if is_active:
            cv2.line(out, (cx0, cy0), (int(det.cx), int(det.cy)), (0, 255, 220), 1, cv2.LINE_AA)

        du = int(round(det.cx - cx0))
        dv = int(round(det.cy - cy0))
        caption = f'{det.label} {int(det.score * 100)}% ({du:+d},{dv:+d}px)'
        cv2.putText(
            out,
            caption,
            (max(4, x1), max(34, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            color,
            1,
            cv2.LINE_AA,
        )

    # Dim only the 26px/24px HUD bands in-place (avoids copying the entire 640x480 frame).
    if h >= 50:
        band_bg = np.array((18, 22, 28), dtype=np.float32) * 0.72
        out[:26] = np.clip(out[:26].astype(np.float32) * 0.28 + band_bg, 0, 255).astype(np.uint8)
        out[h - 24:] = np.clip(
            out[h - 24:].astype(np.float32) * 0.28 + band_bg, 0, 255
        ).astype(np.uint8)

    state = str(telemetry.get('state', 'SEARCHING')) if telemetry else 'VISION'
    picked = int(telemetry.get('picked_count', 0)) if telemetry else 0
    total = int(telemetry.get('mission_total', 3)) if telemetry else 3
    top_text = (
        f'STATE: {state}  |  PICKED: {picked}/{total}  '
        f'|  SRC: {source_tag} ({len(detections)} dets)'
    )
    cv2.putText(
        out, top_text, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (235, 245, 255), 1, cv2.LINE_AA
    )

    if telemetry:
        tcp = telemetry.get('tcp_mm', [0, 0, 0])
        grasp = str(telemetry.get('last_grasp', 'IDLE'))
        bot_text = f'TCP: ({tcp[0]:+.0f},{tcp[1]:+.0f},{tcp[2]:+.0f})mm  |  GRASP: {grasp}'
    else:
        bot_text = f'EYE-IN-HAND CAM {w}x{h}'
    cv2.putText(
        out, bot_text, (8, h - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (140, 230, 255), 1, cv2.LINE_AA
    )
    return out


def _image_msg_to_bgr(msg) -> Optional[np.ndarray]:
    if msg.height <= 0 or msg.width <= 0:
        return None
    enc = msg.encoding.lower()
    if enc in ('rgb8', 'bgr8'):
        channels = 3
    elif enc in ('rgba8', 'bgra8'):
        channels = 4
    else:
        return None

    step = int(msg.step) if msg.step > 0 else msg.width * channels
    if step < msg.width * channels or len(msg.data) < step * msg.height:
        return None
    raw = np.frombuffer(msg.data, dtype=np.uint8, count=step * msg.height)
    arr = raw.reshape((msg.height, step))[:, : msg.width * channels].reshape(
        (msg.height, msg.width, channels)
    )
    if enc == 'rgb8':
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    return arr


def _run_ros_node() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from vision_msgs.msg import (
        Detection2D,
        Detection2DArray,
        ObjectHypothesisWithPose,
    )

    class SimTargetDetector(Node):
        """Publish /detections and HUD-annotated /detection_image."""

        def __init__(self) -> None:
            """Configure image/YOLO/telemetry subscriptions and output publishers."""
            super().__init__('sim_target_detector')
            self.detector_mode = str(
                self.declare_parameter('detector_mode', 'hybrid').value
            ).lower()
            image_topic = str(
                self.declare_parameter('image_topic', '/arm_camera/image_raw').value
            )
            yolo_topic = str(
                self.declare_parameter('yolo_topic', '/yolo/detections').value
            )
            self.min_area_px = float(self.declare_parameter('min_area_px', 250.0).value)
            self.yolo_timeout_s = float(
                self.declare_parameter('yolo_timeout_s', 0.6).value
            )

            self._latest_yolo: Optional[Detection2DArray] = None
            self._latest_yolo_time = 0.0
            self._telemetry: Optional[Dict[str, object]] = None

            self.det_pub = self.create_publisher(Detection2DArray, '/detections', 10)
            self.img_pub = self.create_publisher(Image, '/detection_image', 10)

            img_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(Image, image_topic, self._on_image, img_qos)
            self.create_subscription(
                String, '/auto_grasp/telemetry', self._on_telemetry, 10
            )
            if self.detector_mode == 'hybrid':
                self.create_subscription(
                    Detection2DArray, yolo_topic, self._on_yolo, 10
                )
            self.get_logger().info(
                f'sim_target_detector ready (mode={self.detector_mode}, image={image_topic})'
            )

        def _on_telemetry(self, msg: String) -> None:
            try:
                self._telemetry = json.loads(msg.data)
            except Exception:
                pass

        def _on_yolo(self, msg: Detection2DArray) -> None:
            if not msg.detections:
                self._latest_yolo = None
                self._latest_yolo_time = 0.0
                return
            self._latest_yolo = msg
            self._latest_yolo_time = time.monotonic()

        def _on_image(self, msg: Image) -> None:
            bgr = _image_msg_to_bgr(msg)
            if bgr is None:
                return

            now = time.monotonic()
            use_yolo = (
                self.detector_mode == 'hybrid'
                and self._latest_yolo is not None
                and (now - self._latest_yolo_time) <= self.yolo_timeout_s
            )
            if use_yolo and self._latest_yolo is not None:
                self.det_pub.publish(self._latest_yolo)
                if self.img_pub.get_subscription_count() > 0:
                    yolo_items = [
                        ColorDetection(
                            label=d.id
                            or (d.results[0].hypothesis.class_id if d.results else 'obj'),
                            class_id=d.results[0].hypothesis.class_id if d.results else '',
                            score=float(d.results[0].hypothesis.score) if d.results else 0.0,
                            cx=float(d.bbox.center.position.x),
                            cy=float(d.bbox.center.position.y),
                            width=float(d.bbox.size_x),
                            height=float(d.bbox.size_y),
                            area=float(d.bbox.size_x * d.bbox.size_y),
                        )
                        for d in self._latest_yolo.detections
                    ]
                    vis = draw_detections(
                        bgr, yolo_items, source_tag='yolo', telemetry=self._telemetry
                    )
                    self._publish_vis(vis, msg.header)
                return

            dets = detect_color_targets(bgr, min_area_px=self.min_area_px)
            arr = Detection2DArray()
            arr.header = msg.header
            for det in dets:
                d2d = Detection2D()
                d2d.header = msg.header
                d2d.id = det.label
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = det.class_id
                hyp.hypothesis.score = det.score
                d2d.results.append(hyp)
                d2d.bbox.center.position.x = det.cx
                d2d.bbox.center.position.y = det.cy
                d2d.bbox.size_x = det.width
                d2d.bbox.size_y = det.height
                arr.detections.append(d2d)
            self.det_pub.publish(arr)

            if self.img_pub.get_subscription_count() > 0:
                vis = draw_detections(
                    bgr, dets, source_tag='sim_color', telemetry=self._telemetry
                )
                self._publish_vis(vis, msg.header)

        def _publish_vis(self, bgr: np.ndarray, header) -> None:
            out = Image()
            out.header = header
            out.height, out.width = bgr.shape[:2]
            out.encoding = 'bgr8'
            out.is_bigendian = 0
            out.step = int(out.width * 3)
            out.data = bgr.tobytes()
            self.img_pub.publish(out)

    rclpy.init()
    node = SimTargetDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    _run_ros_node()
