#!/usr/bin/env python3
"""Convert Rockchip-optimised YOLOv8 / YOLO11 / Open-Vocab ONNX to RKNN for RK3588.

Examples:
    # Standard INT8 YOLOv8s/m or YOLO11s/m (Rockchip model-zoo export)
    python3 tools/rknn/convert_yolov8.py \
      --onnx /tmp/yolov8m.onnx --dataset /tmp/coco_eval/calib.txt \
      --out ros/src/umeonigiri_vision/models/yolov8m-zoo.rknn

    # Hybrid quantization (INT8 backbone + FP16 detection heads for higher accuracy at INT8 speed)
    python3 tools/rknn/convert_yolov8.py \
      --onnx /tmp/yolo11m-zoo.onnx --dataset /tmp/calib/dataset.txt --quant hybrid \
      --out ros/src/umeonigiri_vision/models/yolo11m-zoo.rknn
"""
from __future__ import annotations

import argparse
import os
import tempfile
from pathlib import Path


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onnx", required=True)
    parser.add_argument("--dataset", default="", help="Calibration image list (required for i8/hybrid)")
    parser.add_argument("--out", required=True)
    parser.add_argument("--input-size", type=int, default=640)
    parser.add_argument("--input-width", type=int, default=0, help="Optional non-square width (multiple of 32, e.g. 640)")
    parser.add_argument("--input-height", type=int, default=0, help="Optional non-square height (multiple of 32, e.g. 384)")
    parser.add_argument("--quant", choices=["i8", "hybrid", "fp16"], default="i8")
    parser.add_argument("--platform", default="rk3588")
    parser.add_argument("--opt-level", type=int, choices=[0, 1, 2, 3], default=3)
    args = parser.parse_args(argv)

    args.resolved_width = args.input_width if args.input_width > 0 else args.input_size
    args.resolved_height = args.input_height if args.input_height > 0 else args.input_size
    if args.resolved_width <= 0 or args.resolved_width % 32 != 0 or args.resolved_height <= 0 or args.resolved_height % 32 != 0:
        parser.error("--input-size/--input-width/--input-height must be positive multiples of 32")
    if not Path(args.onnx).is_file():
        parser.error(f"--onnx file not found: {args.onnx}")
    if args.quant in ("i8", "hybrid"):
        if not args.dataset:
            parser.error(f"--dataset is required when --quant {args.quant}")
        if not Path(args.dataset).is_file():
            parser.error(f"--dataset file not found: {args.dataset}")
    return args


def _patch_hybrid_cfg_for_yolo_heads(cfg_path: Path) -> int:
    """Force YOLO detection head output layers to float16 in RKNN hybrid quantization cfg."""
    import yaml

    data = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Hybrid quantization cfg must be a YAML mapping: {cfg_path}")
    custom = data.get("custom_quantize_layers")
    if not isinstance(custom, dict):
        custom = {}
    layers = data.get("layer_quantize_dtype") or data.get("quantize_parameters") or {}
    patched = 0
    # Mark Detect cv2/cv3 regression & classification heads (reg_0..2, cls_0..2) as float16.
    # Exclude ReduceSum/sum_ (RKNN lowers ReduceSum to an internal Conv that aborts if forced to float16)
    # and synthetic *_int8 tail entries.
    head_keywords = ("reg_", "cls_", "cv2.", "cv3.", "dfl")
    skip_keywords = ("ReduceSum", "sum_", "_int8", "_tile")
    for name in list(layers.keys()):
        sname = str(name)
        if any(sk in sname for sk in skip_keywords):
            continue
        if any(kw in sname for kw in head_keywords):
            custom[name] = "float16"
            patched += 1
    data["custom_quantize_layers"] = custom
    cfg_path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return patched


def main() -> int:
    args = parse_args()
    from rknn.api import RKNN

    do_quant = args.quant in ("i8", "hybrid")
    onnx_path = Path(args.onnx).resolve()
    dataset_path = Path(args.dataset).resolve() if args.dataset else None
    out_path = Path(args.out).resolve()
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
            model=str(onnx_path),
            input_size_list=[[1, 3, args.resolved_height, args.resolved_width]],
        ) != 0:
            raise RuntimeError(f"rknn.load_onnx failed for {onnx_path}")

        if args.quant == "hybrid":
            with tempfile.TemporaryDirectory(prefix="rknn_hybrid_") as tmp_dir:
                tmp_path = Path(tmp_dir)
                stem = onnx_path.stem
                cfg_file = tmp_path / f"{stem}.quantization.cfg"
                model_file = tmp_path / f"{stem}.model"
                data_file = tmp_path / f"{stem}.data"
                prev_cwd = os.getcwd()
                os.chdir(tmp_dir)
                try:
                    if rknn.hybrid_quantization_step1(
                        dataset=str(dataset_path),
                        proposal=False,
                        rknn_batch_size=1,
                    ) != 0:
                        raise RuntimeError("rknn.hybrid_quantization_step1 failed")
                    if not cfg_file.exists():
                        candidates = sorted(tmp_path.glob("*.quantization.cfg"))
                        if not candidates:
                            raise RuntimeError("hybrid_quantization_step1 output not found")
                        cfg_file = candidates[0]
                        stem = cfg_file.name[:-len(".quantization.cfg")]
                        model_file = tmp_path / f"{stem}.model"
                        data_file = tmp_path / f"{stem}.data"
                    if not (cfg_file.exists() and model_file.exists() and data_file.exists()):
                        raise RuntimeError("hybrid_quantization_step1 outputs are incomplete")
                    patched = _patch_hybrid_cfg_for_yolo_heads(cfg_file)
                    print(f"hybrid quantization: promoted {patched} head layers to float16")
                    # rknn-toolkit2 requires a fresh RKNN instance (no load_onnx) before step2.
                    rknn.release()
                    rknn = None
                    rknn = RKNN(verbose=False)
                    if rknn.config(**config_kwargs) != 0:
                        raise RuntimeError("rknn.config failed before hybrid_quantization_step2")
                    if rknn.hybrid_quantization_step2(
                        model_input=str(model_file),
                        data_input=str(data_file),
                        model_quantization_cfg=str(cfg_file),
                    ) != 0:
                        raise RuntimeError("rknn.hybrid_quantization_step2 failed")
                finally:
                    os.chdir(prev_cwd)
        else:
            if rknn.build(
                do_quantization=do_quant,
                dataset=str(dataset_path) if do_quant else None,
            ) != 0:
                raise RuntimeError("rknn.build failed")
        if rknn.export_rknn(str(out_path)) != 0:
            raise RuntimeError(f"rknn.export_rknn failed for {out_path}")
    finally:
        if rknn is not None:
            rknn.release()
    print(f"saved {out_path} ({args.platform}, {args.quant}, {args.resolved_width}x{args.resolved_height})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
