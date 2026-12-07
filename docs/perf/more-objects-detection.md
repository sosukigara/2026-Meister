# Detecting More Objects (2026-11-26)

## Conclusion

Switched the RKNN model from `yolov8n-zoo.rknn` -> **`yolov8s-zoo.rknn`** and set `s` as the default. Across 11 crowded COCO val2017 images with **537 objects** (official GT), recall improved from **21.0% -> 38.0%**, while maintaining 25Hz and ~16% CPU.

However, **in crowded scenes, roughly 60% of objects are still missed**.
This does not achieve "reliable detection of all objects" (unmet gaps are explicitly noted below).

## Evaluation Set

- Official annotations: COCO val2017 `instances_val2017.json` (20MB, 5000 images / 36781 anns)
- Selected top 11 images with the highest object counts (41-62 objects per image, **537 GT** total)
- GT uses official bboxes (`iscrowd=0`) directly; model outputs are not used as ground truth.
- Evaluator: [evaluate_coco_subset.py](evaluate_coco_subset.py), matching at IoU >= 0.5 with class match.

## Results (conf 0.45 / NMS 0.45)

| Model / Method | TP | FP | recall | precision | small | medium | large |
|---|---|---|---|---|---|---|---|
| yolov8n (current) | 113 | 21 | **21.0%** | 84.3% | 6/244 | 64/224 | 43/69 |
| yolov8n conf 0.25 | 159 | 92 | 29.6% | 63.3% | - | - | - |
| yolov8n 2x2 tile | 178 | 129 | 33.1% | 58.0% | 34/244 | 108/224 | 36/69 |
| **yolov8s (selected)** | 204 | 58 | **38.0%** | 77.9% | 33/244 | 119/224 | 52/69 |
| yolov8s conf 0.35 | 235 | 107 | 43.8% | 68.7% | 49/244 | 131/224 | 55/69 |

- Lowering the threshold to 0.25 raises recall, but precision drops to 63%, which cannot be considered "reliable," so it was rejected.
- 2x2 tiling raises recall, but FP increases to 129 and inference becomes 4x slower, so it was rejected.
- `yolov8s` improved across all object sizes (small 6->33, large 43->52) while keeping precision at 78%.

### Existing Simple Regression Set (GT Corrected)

Added a partial person on the left edge of `bus.jpg` to GT (previously treated as a false positive):

| Model | bus.jpg | person_dog_horse.jpg | Mean IoU |
|---|---|---|---|
| yolov8n | 4/5 | 3/3 | 0.918 / 0.945 |
| **yolov8s** | **5/5** | **3/3** | **0.960 / 0.960** |

## Implementation

- Added [convert_yolov8.py](../../tools/rknn/convert_yolov8.py) (runs on aarch64 with `rknn-toolkit2` 2.5.0).
  Converts Rockchip-optimized ONNX to RKNN with INT8 quantization.
  Calibration uses 60 COCO images (originals + flips + brightness variations + 4-way crops).
- Changed the default model in `pc_vision.launch.py` and `vision_node_common.py` to **prefer `yolov8s`, falling back to `yolov8n`** (R2: selection in one place per launch path).
- `.rknn` is gitignored, so the model itself is not committed.
  See [tools/rknn/README.md](../../tools/rknn/README.md) and below for generation steps.

```bash
# Model generation (already run on this machine)
wget -O /tmp/yolov8s.onnx '<Rockchip model-zoo yolov8s.onnx URL>'
python3 tools/rknn/convert_yolov8.py \
  --onnx /tmp/yolov8s.onnx --dataset /tmp/coco_eval/calib.txt \
  --out ros/src/umeonigiri_vision/models/yolov8s-zoo.rknn
./build.sh   # copy to install share
```

## Runtime (Default Launch)

```bash
ros2 launch umeonigiri_vision pc_vision.launch.py backend:=npu \
  output_fps:=25.0 annotated_width:=320 conf_threshold:=0.45
```

Measured: `/detections` **24.723 Hz**, `yolo_grasp_node` CPU **16.5%**,
Web UI **24.7 fps** (`frame_age` 13ms). Confirmed launch parameter `model` is
`.../models/yolov8s-zoo.rknn`. Build succeeded, 233 tests 0 failures.

## Physical Camera Threshold Tuning (2026-11-27)

Following feedback that "objects in frame were not being detected in the Web UI,"
we measured the 20-second non-empty detection rate across `conf` values on the physical camera (viewing a bed area).

| conf | Non-empty / Total detections | Main labels | CPU | /detections |
|---|---|---|---|---|
| 0.45 (old default) | 54 / 496 (11%) | bed 51 | 29.2% | 24.7 Hz |
| 0.40 | 43 / 435 (10%) | bed 43 | 40.2% | 24.7 Hz |
| 0.35 | 139 / 440 (32%) | bed 139, book 1 | 43.8% | 24.7 Hz |
| **0.32 (new default)** | **331 / 495 (67%)** | bed 342, person 3, toilet 1 | **47.0%** | **24.7 Hz** |
| 0.30 | 358 / 433 (83%) | bed 387, book 9, remote 1, person 2 | 48.9% | 24.7 Hz |

Accuracy trade-off on 537 COCO objects:

| conf | recall | precision | F1 |
|---|---|---|---|
| 0.45 | 38% | 77% | 51 |
| **0.32** | **45%** | **66%** | **54** |
| 0.30 | 46% | 64% | 54 |

`0.30` further increases non-empty rate, but CPU reaches 48.9%, approaching 50%, so **`0.32` was chosen as the new default** (`conf_threshold` in `pc_vision.launch.py`).
While maintaining 25Hz and CPU <= 50%, frames with detections in live footage increased from 11% -> 67%.

The few `person` / `toilet` detections are likely false positives and are not completely eliminated (**Needs Verification**). Raising the threshold reduces them, but also reduces `bed` detections.

### Securing CPU Headroom

When re-measuring the default launch at `conf 0.32`, CPU rose to 49.6%, barely under 50%.
We modified the C++ node so that grasp contour analysis (`ComputeGrasp`) runs only when `/grasp_image` has subscribers, and the image is likewise published only when subscribers are present (the Web UI only subscribes to `/detections` and `/detection_image`).

Final measurement (default launch, `conf=0.32` / `annotated_width=320` / `output_fps=25`):

| Item | Value |
|---|---|
| Non-empty detections | **495 / 495** (20s, mainly `bed`, occasionally `book`) |
| `/detections` | **24.707 Hz** |
| Detection node CPU | **39.2%** (headroom below 50%) |
| Web UI | **24.7 fps**, `frame_age` 36ms, 320x240 |

Visually confirmed green bounding boxes and `bed 59%` displayed on the Web UI recognition monitor.

## Unmet / Caveats

- Even at `conf 0.32`, recall on crowded COCO images remains at 45%, so **not all objects are detected**. Small objects (<1024px^2) remain especially weak.
  Increasing detection count further requires a higher-accuracy model, higher-resolution input, or multi-scale inference, and compatibility with 25Hz / <= 50% CPU is unverified (**Needs Verification**).
- Confirmed that COCO-class objects such as `bed` appear in the physical camera and are continuously detected at `conf 0.32`.
  On the other hand, physical mounting as an arm camera and detecting all field objects **Need Verification**.
- Score pinning under INT8 quantization still remains.
