#!/usr/bin/env python3
"""RKNN YOLOv8n + OpenCV contour grasp stream node."""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import ok as rclpy_ok
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

IMG_SIZE = (640, 640)          # (w, h)
OBJ_THRES = 0.45
NMS_THRES = 0.45
MAX_DET = 30


def load_labels(path: str) -> list[str]:
    try:
        with open(path, encoding="utf-8") as f:
            return [line.strip() for line in f if line.strip()]
    except OSError as exc:
        raise RuntimeError(f"ラベルファイルを読めません: {path}: {exc}") from exc


def sigmoid(x: np.ndarray) -> np.ndarray:
    clipped = np.clip(x, -80.0, 80.0)
    return 1.0 / (1.0 + np.exp(-clipped))


def anchor_decode(reg: np.ndarray, cls: np.ndarray, thres: float,
                  raw_logits: bool = False):
    """Filter anchors before DFL exp/softmax decoding."""
    if (reg is None or cls is None or reg.ndim != 4 or cls.ndim != 4
            or reg.shape[0] < 1 or cls.shape[0] < 1
            or reg.shape[1] != 64 or cls.shape[1] <= 0
            or reg.shape[2:] != cls.shape[2:]):
        return None
    score_map = cls[0].max(axis=0)                 # (h, w)
    ys, xs = np.nonzero(np.isfinite(score_map) & (score_map >= thres))
    if len(ys) == 0:
        return None
    grid_h, grid_w = score_map.shape
    if grid_h <= 0 or grid_w <= 0:
        return None
    stride_x, stride_y = IMG_SIZE[0] / grid_w, IMG_SIZE[1] / grid_h

    sel = reg[0][:, ys, xs]                        # (64, N)
    v = sel.reshape(4, 16, -1).astype(np.float32)
    v = v - v.max(axis=1, keepdims=True)
    np.exp(v, out=v)
    v /= np.maximum(v.sum(axis=1, keepdims=True), 1e-12)
    acc = np.arange(16, dtype=np.float32).reshape(1, 16, 1)
    dist = (v * acc).sum(axis=1)                   # (4, N)

    cx = (xs + 0.5 - dist[0]) * stride_x
    cy = (ys + 0.5 - dist[1]) * stride_y
    cx2 = (xs + 0.5 + dist[2]) * stride_x
    cy2 = (ys + 0.5 + dist[3]) * stride_y
    boxes = np.stack((cx, cy, cx2, cy2), axis=1).astype(np.float32)

    probs = cls[0][:, ys, xs].T.astype(np.float32)  # (N, 80)
    if raw_logits:
        probs = sigmoid(probs)
    class_ids = probs.argmax(axis=1)
    scores = probs[np.arange(len(class_ids)), class_ids]
    finite_mask = np.isfinite(boxes).all(axis=1) & np.isfinite(scores)
    if not finite_mask.any():
        return None
    return boxes[finite_mask], class_ids[finite_mask], scores[finite_mask]


def post_process(outputs: list[np.ndarray] | None, obj_thres: float,
                 raw_logits: bool = False):
    empty = (np.zeros((0, 4), np.float32), np.zeros((0,), np.int32),
             np.zeros((0,), np.float32))
    if not outputs or len(outputs) < 6 or len(outputs) % 3 != 0:
        return empty
    raw_thres = float(obj_thres)
    if not math.isfinite(raw_thres):
        raw_thres = OBJ_THRES
    obj_thres = min(max(raw_thres, 1e-4), 1.0 - 1e-4)
    # Rockchip model_zoo 9-output models already apply sigmoid inside the graph.
    thres = math.log(obj_thres / (1.0 - obj_thres)) if raw_logits else obj_thres
    boxes, class_ids, scores = [], [], []
    per = len(outputs) // 3
    for i in range(3):
        decoded = anchor_decode(
            outputs[per * i], outputs[per * i + 1], thres, raw_logits=raw_logits)
        if decoded is None:
            continue
        boxes.append(decoded[0])
        class_ids.append(decoded[1])
        scores.append(decoded[2])
    if not boxes:
        return empty

    boxes = np.concatenate(boxes)
    class_ids = np.concatenate(class_ids)
    scores = np.concatenate(scores)

    # Class-aware NMS (cv2.dnn.NMSBoxesBatched expects [x, y, w, h] + class_ids).
    xywh_arr = np.concatenate((boxes[:, 0:2], boxes[:, 2:4] - boxes[:, 0:2]), axis=1)
    if hasattr(cv2.dnn, "NMSBoxesBatched"):
        ids = cv2.dnn.NMSBoxesBatched(
            xywh_arr.tolist(), scores.tolist(), class_ids.tolist(), obj_thres, NMS_THRES)
        ids = np.asarray(ids, dtype=np.int32).reshape(-1).tolist()
    else:
        ids = []
        for cid in np.unique(class_ids):
            mask = class_ids == cid
            kept = cv2.dnn.NMSBoxes(
                xywh_arr[mask].tolist(), scores[mask].tolist(), obj_thres, NMS_THRES)
            if len(kept) == 0:
                continue
            orig = np.nonzero(mask)[0]
            ids.extend(orig[np.asarray(kept, dtype=np.int32).reshape(-1)].tolist())
        ids.sort(key=lambda i: float(scores[i]), reverse=True)
    if len(ids) == 0:
        return empty
    ids = np.asarray(ids, dtype=np.int32).reshape(-1)[:MAX_DET]
    return boxes[ids], class_ids[ids], scores[ids]


class GraspTarget:
    def __init__(self, min_area_ratio: float = 0.15) -> None:
        self.min_area_ratio = min_area_ratio

    def compute(self, image_bgr: np.ndarray,
                box: tuple[int, int, int, int]) -> dict | None:
        if (image_bgr is None or image_bgr.size == 0
                or image_bgr.ndim != 3 or image_bgr.shape[2] != 3):
            return None
        if len(box) != 4 or not all(math.isfinite(float(v)) for v in box):
            return None
        x0, y0, x1, y1 = (int(box[0]), int(box[1]), int(box[2]), int(box[3]))
        x0, y0 = max(0, x0), max(0, y0)
        x1 = min(image_bgr.shape[1], x1)
        y1 = min(image_bgr.shape[0], y1)
        if x1 - x0 < 12 or y1 - y0 < 12:
            return None
        roi = image_bgr[y0:y1, x0:x1]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (3, 3), 0)
        _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        roi_area = float(roi.shape[0] * roi.shape[1])
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            # Filter out full-frame background and tiny noise contours.
            if area < roi_area * self.min_area_ratio or area > roi_area * 0.95:
                continue
            if best is None or area > best[0]:
                best = (area, contour)
        if best is None:
            return None
        rect = cv2.minAreaRect(best[1])
        (cx, cy), (w, h), angle = rect
        # Align gripper opening along major axis; cv2.minAreaRect angle is in (-90, 0].
        if w < h:
            w, h = h, w
            angle += 90.0
        if angle > 90.0:
            angle -= 180.0
        return {
            "center": (int(x0 + cx), int(y0 + cy)),
            "size": (float(w), float(h)),
            "angle_deg": float(angle),
            "rect": ((float(x0 + cx), float(y0 + cy)), (float(w), float(h)), float(angle)),
        }


class GraspNode(Node):
    def __init__(self, model: str, labels: list[str], device: str, topic: str,
                 capture_w: int, capture_h: int, conf: float,
                 display_fps: float) -> None:
        super().__init__("yolo_grasp")
        from rknnlite.api import RKNNLite  # pyright: ignore[reportMissingImports]  (Orange Pi RKNN runtime only)

        self._labels = labels
        self._conf = conf if math.isfinite(conf) else OBJ_THRES
        self._display_period = (
            1.0 / display_fps if (math.isfinite(display_fps) and display_fps > 0.0) else 0.0
        )
        self._grasp = GraspTarget()
        # Keep topic names compatible with Web UI and arm controller.
        self._pub = self.create_publisher(Image, topic, 1)
        self._pub_detections = self.create_publisher(Detection2DArray, "detections", 10)
        self._pub_image = self.create_publisher(Image, "detection_image", 10)
        # depth=1 drops stale targets for arm control.
        self._pub_target = self.create_publisher(
            Detection2DArray, "target",
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE))
        self._device = device
        self._topic = topic

        self._rknn_lock = threading.Lock()
        self._rknn = RKNNLite()
        if self._rknn.load_rknn(model) != 0:
            self._rknn.release()
            self._rknn = None
            raise RuntimeError(f"モデルを読めません: {model}")
        if self._rknn.init_runtime(core_mask=RKNNLite.NPU_CORE_0) != 0:
            self._rknn.release()
            self._rknn = None
            raise RuntimeError("NPU の初期化に失敗")

        self._cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, capture_w)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, capture_h)
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self._cap.isOpened():
            self._cap.release()
            self._cap = None
            self._rknn.release()
            self._rknn = None
            raise RuntimeError(f"カメラを開けません: {device}")

        self._lock = threading.Lock()
        self._frame_cond = threading.Condition(self._lock)
        self._has_frame = False
        self._latest = None
        self._detections: list[dict] = []
        self._infer_ms = 0.0
        self._frames = 0
        self._last_publish = 0.0
        self._read_failures = 0
        self._capture_w = capture_w
        self._capture_h = capture_h
        self._stop = False
        self._closed = False
        # Reuse RGB letterbox canvas to eliminate per-frame 640x640x3 allocations.
        self._canvas_rgb = np.full((IMG_SIZE[1], IMG_SIZE[0], 3), 114, np.uint8)
        self._last_pad_shape = (0, 0)
        self.get_logger().info(f"入力 {IMG_SIZE} / ラベル {len(labels)} 件 / {device}")

    def stop(self) -> None:
        with self._frame_cond:
            self._stop = True
            self._frame_cond.notify_all()

    def close(self, release_rknn: bool = True) -> None:
        if self._closed:
            return
        self._closed = True
        with self._frame_cond:
            self._stop = True
            self._frame_cond.notify_all()
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        if release_rknn and self._rknn is not None and self._rknn_lock.acquire(timeout=1.0):
            try:
                if self._rknn is not None:
                    self._rknn.release()
                    self._rknn = None
            finally:
                self._rknn_lock.release()

    def run(self) -> None:
        infer = threading.Thread(target=self._infer_loop, daemon=True)
        infer.start()
        try:
            self._capture_loop()
        finally:
            self.stop()
            infer.join(timeout=2.0)
            self.close(release_rknn=not infer.is_alive())

    def _capture_loop(self) -> None:
        while rclpy_ok() and not self._stop:
            cap = self._cap
            if cap is None:
                time.sleep(0.05)
                continue
            ok, frame = cap.read()
            if not ok or frame is None:
                self._read_failures += 1
                if self._read_failures % 50 == 0:
                    self.get_logger().warn("カメラを開き直します")
                    cap.release()
                    cap = cv2.VideoCapture(self._device, cv2.CAP_V4L2)
                    self._cap = cap
                    if cap.isOpened():
                        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._capture_w)
                        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._capture_h)
                        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    else:
                        cap.release()
                        time.sleep(0.2)
                        continue
                time.sleep(0.005)
                continue
            self._read_failures = 0
            with self._frame_cond:
                self._latest = frame
                self._has_frame = True
                self._frame_cond.notify()
            now = time.monotonic()
            if now - self._last_publish < self._display_period:
                continue  # Rate-limit publishing while draining camera frames.
            self._last_publish = now
            stamp = self.get_clock().now().to_msg()
            has_grasp_sub = self._pub.get_subscription_count() > 0
            has_annot_sub = self._pub_image.get_subscription_count() > 0
            if has_grasp_sub or has_annot_sub:
                canvas = self._compose(frame)
                # Serialize the annotated frame once and reuse across both image topics.
                img_msg = self._to_msg(canvas, stamp)
                if has_grasp_sub:
                    self._pub.publish(img_msg)
                if has_annot_sub:
                    self._pub_image.publish(img_msg)
            with self._lock:
                detections = list(self._detections)
                infer_ms = self._infer_ms
            self._publish_detections(stamp, detections)
            self._frames += 1
            if self._frames % 60 == 0:
                self.get_logger().info(
                    f"表示 {self._frames} フレーム  推論 {infer_ms:.1f} ms  "
                    f"検出 {len(detections)}")

    def _infer_loop(self) -> None:
        while rclpy_ok() and not self._stop:
            with self._frame_cond:
                if not self._has_frame and not self._stop:
                    self._frame_cond.wait(timeout=0.05)
                if not self._has_frame or self._stop:
                    continue
                frame = self._latest
                self._has_frame = False
            if frame is None:
                continue
            try:
                t0 = time.perf_counter()
                detections = self._detect(frame)
                infer_ms = (time.perf_counter() - t0) * 1000.0
                with self._lock:
                    self._detections = detections
                    self._infer_ms = infer_ms
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"推論に失敗しました (フレームを捨てます): {exc}")

    def _detect(self, frame: np.ndarray) -> list[dict]:
        # Letterbox to 640x640 preserving aspect ratio.
        if frame is None or frame.size == 0 or frame.ndim != 3 or frame.shape[2] != 3:
            return []
        h, w = frame.shape[:2]
        if h <= 0 or w <= 0:
            return []
        scale = min(IMG_SIZE[0] / w, IMG_SIZE[1] / h)
        nw = min(IMG_SIZE[0], max(1, round(w * scale)))
        nh = min(IMG_SIZE[1], max(1, round(h * scale)))
        dx, dy = (IMG_SIZE[0] - nw) // 2, (IMG_SIZE[1] - nh) // 2
        if self._last_pad_shape != (w, h):
            self._canvas_rgb.fill(114)
            self._last_pad_shape = (w, h)
        resized = cv2.resize(frame, (nw, nh))
        cv2.cvtColor(resized, cv2.COLOR_BGR2RGB, dst=self._canvas_rgb[dy:dy + nh, dx:dx + nw])
        rgb = self._canvas_rgb[None, ...]

        with self._rknn_lock:
            if self._rknn is None or self._stop:
                return []
            outputs = self._rknn.inference(inputs=[rgb], data_format="nhwc")
        if outputs is None:
            return []
        boxes, class_ids, scores = post_process(outputs, self._conf)

        results = []
        for box, cid, score in zip(boxes, class_ids, scores, strict=True):
            if not np.isfinite(box).all() or not math.isfinite(float(score)):
                continue
            x0 = int((box[0] - dx) / scale)
            y0 = int((box[1] - dy) / scale)
            x1 = int((box[2] - dx) / scale)
            y1 = int((box[3] - dy) / scale)
            x0, y0 = max(0, x0), max(0, y0)
            x1, y1 = min(w - 1, x1), min(h - 1, y1)
            if x1 - x0 < 8 or y1 - y0 < 8:
                continue
            cid_int = int(cid)
            label = (
                self._labels[cid_int]
                if 0 <= cid_int < len(self._labels)
                else str(cid_int)
            )
            grasp = self._grasp.compute(frame, (x0, y0, x1, y1))
            results.append({
                "class_id": cid_int,
                "label": label,
                "score": float(score),
                "box": (x0, y0, x1, y1),
                "grasp": grasp,
            })
        # Sort largest box first as primary grasp target.
        results.sort(key=lambda r: (r["box"][2] - r["box"][0]) * (r["box"][3] - r["box"][1]),
                     reverse=True)
        return results

    def _compose(self, frame: np.ndarray) -> np.ndarray:
        with self._lock:
            detections = list(self._detections)
            infer_ms = self._infer_ms
        canvas = frame.copy()
        for i, det in enumerate(detections):
            x0, y0, x1, y1 = det["box"]
            is_target = i == 0
            color = (0, 255, 0) if is_target else (200, 200, 200)
            cv2.rectangle(canvas, (x0, y0), (x1, y1), color, 2 if is_target else 1)
            cv2.putText(canvas, f"{det['label']} {det['score']:.2f}",
                        (x0, max(14, y0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            grasp = det["grasp"]
            if grasp is None:
                continue
            rect = grasp["rect"]
            pts = cv2.boxPoints(rect).astype(np.int32)
            cv2.drawContours(canvas, [pts], 0, (0, 255, 255), 2)
            cx, cy = grasp["center"]
            cv2.circle(canvas, (cx, cy), 5, (0, 255, 255), -1)
            if is_target:
                width, _height = grasp["size"]
                cv2.putText(canvas,
                            f"TARGET {det['label']} ({cx},{cy}) "
                            f"angle {grasp['angle_deg']:.1f} deg  width {width:.0f}px",
                            (8, canvas.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            (0, 255, 255), 2)
        cv2.putText(canvas, f"infer {infer_ms:.1f} ms  det {len(detections)}",
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        return canvas

    def _publish_detections(self, stamp, detections: list[dict]) -> None:
        message = Detection2DArray()
        message.header.stamp = stamp
        message.header.frame_id = "camera_link"
        boxes: list[Detection2D] = []
        for det in detections:
            box = Detection2D()
            box.header = message.header
            box.id = det["label"]
            x0, y0, x1, y1 = det["box"]
            box.bbox.center.position.x = float((x0 + x1) / 2)
            box.bbox.center.position.y = float((y0 + y1) / 2)
            if det["grasp"] is not None:
                box.bbox.center.theta = math.radians(det["grasp"]["angle_deg"])
            box.bbox.size_x = float(x1 - x0)
            box.bbox.size_y = float(y1 - y0)
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = str(det["class_id"])
            hypothesis.hypothesis.score = det["score"]
            box.results = [hypothesis]
            boxes.append(box)
        message.detections = boxes
        self._pub_detections.publish(message)
        target = Detection2DArray()
        target.header = message.header
        if boxes:
            target.detections = [boxes[0]]
        self._pub_target.publish(target)

    def _publish_annotated(self, canvas: np.ndarray, stamp) -> None:
        self._pub_image.publish(self._to_msg(canvas, stamp))

    def _to_msg(self, canvas: np.ndarray, stamp) -> Image:
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = "camera_link"
        msg.height, msg.width = canvas.shape[:2]
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = canvas.shape[1] * 3
        msg.data = canvas.tobytes()
        return msg

    def _publish(self, canvas: np.ndarray, stamp) -> None:
        self._pub.publish(self._to_msg(canvas, stamp))


def default_model_labels() -> tuple[str, str]:
    script_dir = Path(__file__).resolve().parent
    prefix = script_dir.parent.parent
    cwd = Path.cwd()
    model_candidates = [
        script_dir.parent / "models" / "yolov8n-zoo.rknn",
        prefix / "share" / "umeonigiri_vision" / "models" / "yolov8n-zoo.rknn",
        cwd / "ros" / "src" / "umeonigiri_vision" / "models" / "yolov8n-zoo.rknn",
        cwd / "tools" / "rknn" / "models" / "yolov8n-zoo.rknn",
        cwd / "yolov8n-zoo.rknn",
    ]
    label_candidates = [
        script_dir.parent / "config" / "coco_labels.txt",
        prefix / "share" / "umeonigiri_vision" / "config" / "coco_labels.txt",
        cwd / "ros" / "src" / "umeonigiri_vision" / "config" / "coco_labels.txt",
        cwd / "tools" / "grasp" / "coco_labels.txt",
    ]
    model = next((p for p in model_candidates if p.exists()), model_candidates[0])
    labels = next((p for p in label_candidates if p.exists()), label_candidates[0])
    return str(model), str(labels)


def main() -> int:
    default_model, default_labels = default_model_labels()
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default=default_model)
    parser.add_argument("--labels", default=default_labels)
    parser.add_argument("--device", default="/dev/video0")
    parser.add_argument("--topic", default="/grasp_image")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--conf", type=float, default=OBJ_THRES,
                        help="信頼度しきい値。誤検出が多いときは上げる")
    parser.add_argument("--display-fps", type=float, default=15.0,
                        help="配信レート上限。CPU を下げたいときは下げる")
    # Parse known args so ROS --ros-args pass through to rclpy.init.
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=[sys.argv[0], *ros_args])
    node = None
    try:
        node = GraspNode(args.model, load_labels(args.labels), args.device,
                         args.topic, args.width, args.height, args.conf,
                         args.display_fps)
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        print(f"起動に失敗: {exc}")
        return 1
    finally:
        if node is not None:
            node.close()
        # rclpy may already be shut down on SIGTERM.
        if rclpy_ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
