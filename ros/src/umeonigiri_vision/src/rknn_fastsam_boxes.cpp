// SPDX-License-Identifier: MIT
#include "umeonigiri_vision/rknn_fastsam.hpp"
#include "umeonigiri_vision/fastsam_decode_guard.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <rknn_api.h>

namespace umeonigiri_vision {
namespace {

struct RawBox {
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
};

float Dequant(int8_t value, int zp, float scale) {
  return (static_cast<float>(value) - static_cast<float>(zp)) * scale;
}

float IntersectionOverUnion(const RawBox& a, const RawBox& b) {
  const float ix0 = std::max(a.x0, b.x0);
  const float iy0 = std::max(a.y0, b.y0);
  const float ix1 = std::min(a.x1, b.x1);
  const float iy1 = std::min(a.y1, b.y1);
  const float iw = std::max(0.0F, ix1 - ix0);
  const float ih = std::max(0.0F, iy1 - iy0);
  const float inter = iw * ih;
  const float area_a = std::max(0.0F, a.x1 - a.x0) * std::max(0.0F, a.y1 - a.y0);
  const float area_b = std::max(0.0F, b.x1 - b.x0) * std::max(0.0F, b.y1 - b.y0);
  const float total = area_a + area_b - inter;
  return total > 1e-6F ? inter / total : 0.0F;
}

FastSamTensorShape TensorShapeFromAttr(const rknn_tensor_attr& attr, size_t bytes) {
  FastSamTensorShape shape;
  shape.n_dims = static_cast<int>(attr.n_dims);
  shape.nchw = attr.fmt == RKNN_TENSOR_NCHW;
  shape.scale = attr.scale;
  shape.bytes = bytes;
  if (attr.n_dims == 4) {
    shape.batch = static_cast<int64_t>(attr.dims[0]);
    shape.channels = static_cast<int64_t>(attr.dims[1]);
    shape.height = static_cast<int64_t>(attr.dims[2]);
    shape.width = static_cast<int64_t>(attr.dims[3]);
  }
  return shape;
}

}  // namespace

bool RknnFastSam::DetectBoxes(
  const cv::Mat& image_bgr, float conf_thres, std::vector<FastSamBox>& boxes_out,
  float iou_thres) {
  boxes_out.clear();
  if (!ok_ || image_bgr.empty() || image_bgr.type() != CV_8UC3 ||
      n_output_ < 10 || proto_idx_ < 0 || input_w_ <= 0 || input_h_ <= 0) {
    return false;
  }
  auto* ctx = static_cast<rknn_context*>(ctx_);
  std::vector<rknn_tensor_attr> attrs(static_cast<size_t>(n_output_));
  for (int i = 0; i < n_output_; ++i) {
    attrs[static_cast<size_t>(i)].index = static_cast<uint32_t>(i);
    if (rknn_query(*ctx, RKNN_QUERY_OUTPUT_ATTR, &attrs[static_cast<size_t>(i)],
                   sizeof(rknn_tensor_attr)) != RKNN_SUCC) {
      return false;
    }
  }
  // Output order of the RK3588 FastSAM-x 640x352 build:
  // [0..5] = 3 heads x (reg, cls), [6..8] = mask coeffs per head, [9] = proto masks.
  for (int i = 0; i < n_output_; ++i) {
    if (attrs[static_cast<size_t>(i)].type != RKNN_TENSOR_INT8) {
      return false;
    }
  }

  cv::resize(image_bgr, resized_buf_, cv::Size(input_w_, input_h_), 0, 0, cv::INTER_LINEAR);
  cv::Mat rgb_canvas(
    input_h_, input_w_, CV_8UC3, reinterpret_cast<uint8_t*>(input_buffer_.data()));
  cv::cvtColor(resized_buf_, rgb_canvas, cv::COLOR_BGR2RGB);

  rknn_input input{};
  input.index = 0;
  input.type = RKNN_TENSOR_UINT8;
  input.size = static_cast<uint32_t>(input_buffer_.size());
  input.fmt = RKNN_TENSOR_NHWC;
  input.buf = input_buffer_.data();
  thread_local std::vector<rknn_output> outputs;
  outputs.assign(static_cast<size_t>(n_output_), rknn_output{});
  for (int i = 0; i < n_output_; ++i) {
    outputs[static_cast<size_t>(i)].index = static_cast<uint32_t>(i);
    outputs[static_cast<size_t>(i)].want_float = 0;
  }
  if (rknn_inputs_set(*ctx, 1, &input) != RKNN_SUCC ||
      rknn_run(*ctx, nullptr) != RKNN_SUCC ||
      rknn_outputs_get(*ctx, static_cast<uint32_t>(n_output_), outputs.data(), nullptr) != RKNN_SUCC) {
    return false;
  }
  struct OutputsReleaseGuard {
    rknn_context ctx;
    uint32_t count;
    rknn_output* ptr;
    ~OutputsReleaseGuard() { rknn_outputs_release(ctx, count, ptr); }
  } release_guard{*ctx, static_cast<uint32_t>(n_output_), outputs.data()};

  const float prob_thres = std::isfinite(conf_thres)
    ? std::clamp(conf_thres, 0.01F, 0.99F) : 0.30F;
  const float safe_iou = std::isfinite(iou_thres)
    ? std::clamp(iou_thres, 0.05F, 0.95F) : 0.5F;
  std::vector<RawBox> candidates;
  for (int head = 0; head < 3; ++head) {
    const rknn_tensor_attr& reg_attr = attrs[static_cast<size_t>(head * 2)];
    const rknn_tensor_attr& cls_attr = attrs[static_cast<size_t>(head * 2 + 1)];
    const size_t reg_idx = static_cast<size_t>(head * 2);
    const size_t cls_idx = reg_idx + 1;
    const FastSamTensorShape reg_shape =
      TensorShapeFromAttr(reg_attr, outputs[reg_idx].size);
    const FastSamTensorShape cls_shape =
      TensorShapeFromAttr(cls_attr, outputs[cls_idx].size);
    FastSamHeadGeometry geo;
    if (!AnalyzeFastSamHead(reg_shape, cls_shape, input_w_, input_h_, geo)) return false;
    const int map_h = geo.map_h;
    const int map_w = geo.map_w;
    const int dfl_bins = geo.dfl_bins;
    const size_t cells = geo.cells;
    const int8_t* reg = static_cast<const int8_t*>(outputs[reg_idx].buf);
    const int8_t* cls = static_cast<const int8_t*>(outputs[cls_idx].buf);
    if (reg == nullptr || cls == nullptr) return false;
    for (int h = 0; h < map_h; ++h) {
      for (int w = 0; w < map_w; ++w) {
        const size_t cell = static_cast<size_t>(h) * static_cast<size_t>(map_w) + static_cast<size_t>(w);
        const float logit = Dequant(cls[cell], cls_attr.zp, cls_attr.scale);
        const float score = 1.0F / (1.0F + std::exp(-logit));
        if (!(score > prob_thres)) {
          continue;
        }
        float dist[4] = {0.0F, 0.0F, 0.0F, 0.0F};
        bool decode_ok = true;
        for (int side = 0; side < 4 && decode_ok; ++side) {
          float vals[32];
          if (dfl_bins > 32) {
            decode_ok = false;
            break;
          }
          float vmax = -std::numeric_limits<float>::infinity();
          for (int bin = 0; bin < dfl_bins; ++bin) {
            const size_t idx =
              (static_cast<size_t>(side * dfl_bins + bin) * cells) + cell;
            const float v = Dequant(reg[idx], reg_attr.zp, reg_attr.scale);
            if (!std::isfinite(v)) {
              decode_ok = false;
              break;
            }
            vals[bin] = v;
            if (v > vmax) {
              vmax = v;
            }
          }
          if (!decode_ok) {
            break;
          }
          float sum = 0.0F;
          float weighted = 0.0F;
          for (int bin = 0; bin < dfl_bins; ++bin) {
            const float value = std::exp(vals[bin] - vmax);
            if (!std::isfinite(value)) {
              decode_ok = false;
              break;
            }
            sum += value;
            weighted += value * static_cast<float>(bin);
          }
          if (!decode_ok || sum <= 1e-8F) {
            decode_ok = false;
            break;
          }
          dist[side] = weighted / sum;
        }
        if (!decode_ok) {
          continue;
        }
        const FastSamDecodedBox decoded =
          DecodeFastSamBox(geo, w, h, dist, input_w_, input_h_);
        RawBox box;
        box.x0 = decoded.x0;
        box.y0 = decoded.y0;
        box.x1 = decoded.x1;
        box.y1 = decoded.y1;
        if (box.x1 <= box.x0 || box.y1 <= box.y0) {
          continue;
        }
        box.score = score;
        candidates.push_back(box);
      }
    }
  }

  std::sort(candidates.begin(), candidates.end(), [](const RawBox& a, const RawBox& b) {
    return a.score > b.score;
  });
  std::vector<char> suppressed(candidates.size(), 0);
  const float sx = static_cast<float>(image_bgr.cols) / static_cast<float>(input_w_);
  const float sy = static_cast<float>(image_bgr.rows) / static_cast<float>(input_h_);
  for (size_t i = 0; i < candidates.size(); ++i) {
    if (suppressed[i]) {
      continue;
    }
    const RawBox& keep = candidates[i];
    FastSamBox out;
    out.x0 = keep.x0 * sx;
    out.y0 = keep.y0 * sy;
    out.x1 = keep.x1 * sx;
    out.y1 = keep.y1 * sy;
    out.score = keep.score;
    boxes_out.push_back(out);
    for (size_t j = i + 1; j < candidates.size(); ++j) {
      if (!suppressed[j] && IntersectionOverUnion(keep, candidates[j]) > safe_iou) {
        suppressed[j] = 1;
      }
    }
  }
  return true;
}

}  // namespace umeonigiri_vision
