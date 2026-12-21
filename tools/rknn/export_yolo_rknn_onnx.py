#!/usr/bin/env python3
"""Export any Ultralytics YOLOv8 / YOLO11 .pt model (official or custom-trained)
to Rockchip rknn_model_zoo 9-output ONNX format compatible with umeonigiri_vision.

Outputs per scale (strides 8, 16, 32):
  - reg_i: [1, 64, H, W]  (raw 4x16 DFL logits)
  - cls_i: [1, nc, H, W]  (sigmoid class probabilities)
  - sum_i: [1,  1, H, W]  (clamped sum of class probabilities for fast pruning)

Example:
    python3 tools/rknn/export_yolo_rknn_onnx.py --model yolo11s.pt --out /tmp/yolo11s-zoo.onnx
    python3 tools/rknn/export_yolo_rknn_onnx.py --model runs/detect/train/weights/best.pt --out /tmp/custom-zoo.onnx
"""
from __future__ import annotations

import argparse
import inspect
from pathlib import Path

import torch
import torch.nn as nn


class RockchipDetectHeadWrapper(nn.Module):
    """Wraps an Ultralytics DetectionModel and emits Rockchip 9-output tensors."""

    def __init__(self, det_model: nn.Module) -> None:
        super().__init__()
        self.model = det_model
        # Locate the Detect head (last module in det_model.model).
        self.detect = det_model.model[-1]
        if not (hasattr(self.detect, "cv2") and hasattr(self.detect, "cv3")):
            raise RuntimeError(
                f"Expected Ultralytics Detect head with cv2/cv3, got {type(self.detect).__name__}"
            )
        self._captured: list[torch.Tensor] = []

        def _pre_hook(_mod, inputs):
            # inputs[0] is list[Tensor] of multi-scale FPN features [P3, P4, P5]
            self._captured = list(inputs[0])

        self._hook = self.detect.register_forward_pre_hook(_pre_hook)

    def forward(self, x: torch.Tensor):
        self._captured = []
        # Run backbone + neck; hook captures inputs to Detect head.
        _ = self.model(x)
        feats = self._captured
        outputs: list[torch.Tensor] = []
        for i in range(len(feats)):
            reg = self.detect.cv2[i](feats[i])
            cls = torch.sigmoid(self.detect.cv3[i](feats[i]))
            score_sum = torch.clamp(cls.sum(dim=1, keepdim=True), 0.0, 1.0)
            outputs.extend([reg, cls, score_sum])
        return tuple(outputs)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, help="Ultralytics .pt model name or path (e.g. yolo11s.pt)")
    parser.add_argument("--out", required=True, help="Output ONNX file path")
    parser.add_argument("--imgsz", type=int, default=640, help="Square input size (default: 640)")
    parser.add_argument("--width", type=int, default=0, help="Optional non-square input width (multiple of 32, e.g. 640)")
    parser.add_argument("--height", type=int, default=0, help="Optional non-square input height (multiple of 32, e.g. 384)")
    parser.add_argument("--opset", type=int, default=12, help="ONNX opset version (default: 12)")
    args = parser.parse_args()

    in_w = args.width if args.width > 0 else args.imgsz
    in_h = args.height if args.height > 0 else args.imgsz
    if in_w <= 0 or in_h <= 0 or in_w % 32 != 0 or in_h % 32 != 0:
        parser.error("Input width/height must be positive multiples of 32")

    from ultralytics import YOLO

    yolo = YOLO(args.model)
    det_model = yolo.model.eval().cpu()
    # Fuse Conv+BN for optimal NPU inference speed and quantization accuracy.
    if hasattr(det_model, "fuse"):
        det_model.fuse()

    wrapper = RockchipDetectHeadWrapper(det_model).eval()
    dummy = torch.zeros(1, 3, in_h, in_w, dtype=torch.float32)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    output_names = []
    for s in range(3):
        output_names.extend([f"reg_{s}", f"cls_{s}", f"sum_{s}"])

    export_kwargs = dict(
        opset_version=args.opset,
        input_names=["images"],
        output_names=output_names,
        do_constant_folding=True,
    )
    if "dynamo" in inspect.signature(torch.onnx.export).parameters:
        export_kwargs["dynamo"] = False

    try:
        with torch.no_grad():
            outs = wrapper(dummy)
            print("Output shapes:", [tuple(t.shape) for t in outs])
            torch.onnx.export(wrapper, dummy, str(out_path), **export_kwargs)
    finally:
        wrapper._hook.remove()

    print(f"Exported Rockchip 9-output ONNX: {out_path} ({out_path.stat().st_size / 1e6:.2f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
