#!/usr/bin/env python3
"""Convert Rockchip-optimised YOLOv8 / YOLO11 / Open-Vocab ONNX to RKNN for RK3588.

Examples:
    # Standard INT8 YOLOv8s/m or YOLO11s/m (Rockchip model-zoo export)
    python3 tools/rknn/convert_yolov8.py \
      --onnx /tmp/yolov8m.onnx --dataset /tmp/coco_eval/calib.txt \
      --out ros/src/umeonigiri_vision/models/yolov8m-zoo.rknn

    # FP16 conversion (higher small-object recall, still 25+ FPS on 3-core NPU pool)
    python3 tools/rknn/convert_yolov8.py \
      --onnx /tmp/yolo11s.onnx --quant fp16 \
      --out ros/src/umeonigiri_vision/models/yolo11s-fp16.rknn
"""
from __future__ import annotations

import argparse
from pathlib import Path


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onnx", required=True)
    parser.add_argument("--dataset", default="", help="Calibration image list (required for i8)")
    parser.add_argument("--out", required=True)
    parser.add_argument("--input-size", type=int, default=640)
    parser.add_argument("--quant", choices=["i8", "fp16"], default="i8")
    parser.add_argument("--platform", default="rk3588")
    parser.add_argument("--opt-level", type=int, choices=[0, 1, 2, 3], default=3)
    args = parser.parse_args(argv)

    if args.input_size <= 0 or args.input_size % 32 != 0:
        parser.error("--input-size must be a positive multiple of 32")
    if not Path(args.onnx).is_file():
        parser.error(f"--onnx file not found: {args.onnx}")
    if args.quant == "i8":
        if not args.dataset:
            parser.error("--dataset is required when --quant i8")
        if not Path(args.dataset).is_file():
            parser.error(f"--dataset file not found: {args.dataset}")
    return args


def main() -> int:
    args = parse_args()
    from rknn.api import RKNN

    do_quant = args.quant == "i8"
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    rknn = RKNN(verbose=False)
    try:
        config_kwargs: dict[str, object] = {
            "mean_values": [[0, 0, 0]],
            "std_values": [[255, 255, 255]],
            "target_platform": args.platform,
            "optimization_level": args.opt_level,
            # Workaround for rknn-toolkit2 2.5.0 SDPA fusion bug on YOLO11 C2PSA attention blocks.
            "disable_rules": ["fuse_exmatmul_add_mul_exsoftmax13_exmatmul_to_sdpa"],
        }
        if do_quant:
            config_kwargs["quantized_dtype"] = "w8a8"
            config_kwargs["quantized_algorithm"] = "normal"
        if rknn.config(**config_kwargs) != 0:
            raise RuntimeError("rknn.config failed")

        if rknn.load_onnx(
            model=args.onnx,
            input_size_list=[[1, 3, args.input_size, args.input_size]],
        ) != 0:
            raise RuntimeError(f"rknn.load_onnx failed for {args.onnx}")
        if rknn.build(
            do_quantization=do_quant,
            dataset=args.dataset if do_quant else None,
        ) != 0:
            raise RuntimeError("rknn.build failed")
        if rknn.export_rknn(str(out_path)) != 0:
            raise RuntimeError(f"rknn.export_rknn failed for {out_path}")
    finally:
        rknn.release()
    print(f"saved {out_path} ({args.platform}, {args.quant}, {args.input_size}x{args.input_size})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
