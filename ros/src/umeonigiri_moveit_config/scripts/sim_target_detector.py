#!/usr/bin/env python3
"""Color-segmented and YOLO-hybrid target detector for Gazebo eye-in-hand grasping."""

from dataclasses import dataclass
import time
from typing import List, Optional, Sequence, Tuple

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
        bgr_color=(40, 40, 235),
    ),
    ColorProfile(
        label='grasp_green_bottle',
        class_id='bottle',
        hsv_ranges=(((42, 90, 60), (85, 255, 255)),),
        bgr_color=(50, 210, 70),
    ),
    ColorProfile(
        label='grasp_orange_ball',
        class_id='sports ball',
        hsv_ranges=(((10, 120, 90), (26, 255, 255)),),
        bgr_color=(20, 145, 255),
    ),
)


def detect_color_targets(
    bgr_image: np.ndarray,
    profiles: Sequence[ColorProfile] = DEFAULT_COLOR_PROFILES,
    min_area_px: float = 250.0,
    max_area_ratio: float = 0.35,
) -> List[ColorDetection]:
    """Detect colored graspable objects in a BGR image."""
    if bgr_image is None or bgr_image.size == 0:
        return []

    img_h, img_w = bgr_image.shape[:2]
    max_area = float(img_h * img_w) * max_area_ratio
    hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    detections: List[ColorDetection] = []
    for prof in profiles:
        mask = np.zeros((img_h, img_w), dtype=np.uint8)
        for lo, hi in prof.hsv_ranges:
            part = cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
            mask = cv2.bitwise_or(mask, part)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        largest = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(largest))
        if area < min_area_px or area > max_area:
            continue

        x, y, w, h = cv2.boundingRect(largest)
        moments = cv2.moments(largest)
        if moments['m00'] > 1e-6:
            cx = moments['m10'] / moments['m00']
            cy = moments['m01'] / moments['m00']
        else:
            cx = x + w * 0.5
            cy = y + h * 0.5

        # Score scales smoothly with contour solidity and visible area.
        fill_ratio = area / max(1.0, float(w * h))
        score = min(0.98, max(0.55, 0.55 + 0.40 * fill_ratio))
        detections.append(
            ColorDetection(
                label=prof.label,
                class_id=prof.class_id,
                score=float(score),
                cx=float(cx),
                cy=float(cy),
                width=float(w),
                height=float(h),
                area=area,
            )
        )

    detections.sort(key=lambda d: d.area, reverse=True)
    return detections


def draw_detections(
    bgr_image: np.ndarray,
    detections: Sequence[ColorDetection],
    source_tag: str = 'sim_color',
) -> np.ndarray:
    """Draw bounding boxes, target centers, and optical crosshair for RViz."""
    out = bgr_image.copy()
    h, w = out.shape[:2]
    cx0, cy0 = w // 2, h // 2
    cv2.line(out, (cx0 - 14, cy0), (cx0 + 14, cy0), (220, 220, 220), 1)
    cv2.line(out, (cx0, cy0 - 14), (cx0, cy0 + 14), (220, 220, 220), 1)

    color_lookup = {p.label: p.bgr_color for p in DEFAULT_COLOR_PROFILES}
    for det in detections:
        color = color_lookup.get(det.label, (0, 230, 230))
        x1 = int(det.cx - det.width * 0.5)
        y1 = int(det.cy - det.height * 0.5)
        x2 = int(det.cx + det.width * 0.5)
        y2 = int(det.cy + det.height * 0.5)
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
        cv2.circle(out, (int(det.cx), int(det.cy)), 4, color, -1)
        caption = f'{source_tag}:{det.label} {det.score:.2f}'
        cv2.putText(
            out,
            caption,
            (max(4, x1), max(16, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            color,
            1,
            cv2.LINE_AA,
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
    from vision_msgs.msg import (
        Detection2D,
        Detection2DArray,
        ObjectHypothesisWithPose,
    )

    class SimTargetDetector(Node):
        """Publish /detections and /detection_image in color or YOLO-hybrid mode."""

        def __init__(self) -> None:
            """Configure image/YOLO subscriptions and output publishers."""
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

            self.det_pub = self.create_publisher(Detection2DArray, '/detections', 10)
            self.img_pub = self.create_publisher(Image, '/detection_image', 10)

            img_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(Image, image_topic, self._on_image, img_qos)
            if self.detector_mode == 'hybrid':
                self.create_subscription(
                    Detection2DArray, yolo_topic, self._on_yolo, 10
                )
            self.get_logger().info(
                f'sim_target_detector ready (mode={self.detector_mode}, image={image_topic})'
            )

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
                yolo_items = [
                    ColorDetection(
                        label=d.id or (d.results[0].hypothesis.class_id if d.results else 'obj'),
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
                vis = draw_detections(bgr, yolo_items, source_tag='yolo')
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

            vis = draw_detections(bgr, dets, source_tag='sim_color')
            self._publish_vis(vis, msg.header)

        def _publish_vis(self, bgr: np.ndarray, header) -> None:
            if self.img_pub.get_subscription_count() == 0:
                return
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
