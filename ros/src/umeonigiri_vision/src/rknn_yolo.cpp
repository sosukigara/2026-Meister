#include "umeonigiri_vision/rknn_yolo.hpp"
#include "umeonigiri_vision/rknn_score_sum_guard.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <rknn_api.h>

#ifdef HAVE_LIBRGA
#include <im2d.h>
#include <rga.h>
#endif

namespace umeonigiri_vision
{
namespace
{

constexpr int kBranchCount = 3;
constexpr int kDflBins = 16;
constexpr int kPadValue = 114;

inline float Dequant(int8_t value, int zp, float scale)
{
  return (static_cast<float>(value) - static_cast<float>(zp)) * scale;
}

inline int RoundHalfToEven(double v)
{
  return static_cast<int>(std::nearbyint(v));
}

rknn_core_mask ToRknnCoreMask(int core_mask)
{
  switch (core_mask) {
    case 1: return RKNN_NPU_CORE_0;
    case 2: return RKNN_NPU_CORE_1;
    case 4: return RKNN_NPU_CORE_2;
    case 3: return RKNN_NPU_CORE_0_1;
    case 7: return RKNN_NPU_CORE_0_1_2;
    default: return RKNN_NPU_CORE_AUTO;
  }
}

#ifdef HAVE_LIBRGA
bool TryRgaResizeBgrToRgb(const cv::Mat & src_bgr, cv::Mat & dst_rgb_roi)
{
  if (!src_bgr.isContinuous() || !dst_rgb_roi.isContinuous()) {
    return false;
  }
  rga_buffer_t src = wrapbuffer_virtualaddr_t(
    const_cast<uint8_t *>(src_bgr.data), src_bgr.cols, src_bgr.rows,
    src_bgr.cols, src_bgr.rows, RK_FORMAT_BGR_888);
  rga_buffer_t dst = wrapbuffer_virtualaddr_t(
    dst_rgb_roi.data, dst_rgb_roi.cols, dst_rgb_roi.rows,
    dst_rgb_roi.cols, dst_rgb_roi.rows, RK_FORMAT_RGB_888);
  return imresize(src, dst) == IM_STATUS_SUCCESS;
}
#endif

}  // namespace

RknnYolo::RknnYolo(const std::string & model_path, int input_size, int core_mask)
: input_size_(input_size), input_w_(input_size), input_h_(input_size)
{
  ok_ = Load(model_path, core_mask) && QueryShapes();
}

RknnYolo::~RknnYolo()
{
  if (ctx_ != nullptr) {
#ifdef HAVE_RKNN_MEM_SYNC
    if (input_mem_ != nullptr) {
      rknn_destroy_mem(*static_cast<rknn_context *>(ctx_), static_cast<rknn_tensor_mem *>(input_mem_));
      input_mem_ = nullptr;
    }
    for (void * mem : output_mems_) {
      if (mem != nullptr) {
        rknn_destroy_mem(*static_cast<rknn_context *>(ctx_), static_cast<rknn_tensor_mem *>(mem));
      }
    }
    output_mems_.clear();
#endif
    rknn_destroy(*static_cast<rknn_context *>(ctx_));
    delete static_cast<rknn_context *>(ctx_);
  }
}

bool RknnYolo::Load(const std::string & model_path, int core_mask)
{
  FILE * file = std::fopen(model_path.c_str(), "rb");
  if (file == nullptr) {
    std::fprintf(stderr, "RKNN モデルを開けません: %s\n", model_path.c_str());
    return false;
  }
  std::fseek(file, 0, SEEK_END);
  const long size = std::ftell(file);
  if (size <= 0) {
    std::fclose(file);
    std::fprintf(stderr, "RKNN モデルサイズが不正です: %ld\n", size);
    return false;
  }
  std::fseek(file, 0, SEEK_SET);
  std::vector<char> model(static_cast<size_t>(size));
  const size_t read = std::fread(model.data(), 1, model.size(), file);
  std::fclose(file);
  if (read != model.size()) {
    return false;
  }

  auto * ctx = new rknn_context(0);
  if (rknn_init(ctx, model.data(), model.size(), 0, nullptr) != RKNN_SUCC) {
    std::fprintf(stderr, "rknn_init に失敗しました\n");
    delete ctx;
    return false;
  }
  if (core_mask != 0) {
    const int ret = rknn_set_core_mask(*ctx, ToRknnCoreMask(core_mask));
    if (ret != RKNN_SUCC) {
      std::fprintf(stderr, "rknn_set_core_mask(%d) 失敗: %d (AUTOで継続)\n", core_mask, ret);
    }
  }
  ctx_ = ctx;
  return true;
}

bool RknnYolo::QueryShapes()
{
  auto * ctx = static_cast<rknn_context *>(ctx_);
  rknn_input_output_num io_num{};
  if (rknn_query(*ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num)) != RKNN_SUCC) {
    return false;
  }
  if (io_num.n_input != 1 || (io_num.n_output != kBranchCount * 3 && io_num.n_output != kBranchCount * 2)) {
    std::fprintf(stderr, "想定外の入出力数です: in=%u out=%u\n", io_num.n_input, io_num.n_output);
    return false;
  }
  n_output_ = static_cast<int>(io_num.n_output);
  branch_stride_ = n_output_ / kBranchCount;

  rknn_tensor_attr attr{};
  attr.index = 0;
  if (rknn_query(*ctx, RKNN_QUERY_INPUT_ATTR, &attr, sizeof(attr)) != RKNN_SUCC) {
    return false;
  }
  if (attr.n_dims < 4) {
    return false;
  }
  int input_h = 0;
  int input_w = 0;
  if (attr.fmt == RKNN_TENSOR_NCHW) {
    input_h = static_cast<int>(attr.dims[2]);
    input_w = static_cast<int>(attr.dims[3]);
  } else {
    input_h = static_cast<int>(attr.dims[1]);
    input_w = static_cast<int>(attr.dims[2]);
  }
  if (input_h <= 0 || input_w <= 0) {
    std::fprintf(stderr, "RKNN 入力形状が不正です: %dx%d\n", input_w, input_h);
    return false;
  }
  input_w_ = input_w;
  input_h_ = input_h;
  input_size_ = std::max(input_w_, input_h_);
  input_buffer_.resize(static_cast<size_t>(input_w_) * input_h_ * 3);

#ifdef HAVE_RKNN_MEM_SYNC
  // DMA zero-copy input via rknn_mem_sync (librknnrt 2.x).
  // Only enable when row stride has no extra padding so contiguous cv::Mat matches DMA layout.
  const bool stride_contiguous =
    (attr.w_stride == 0 || attr.w_stride == static_cast<uint32_t>(input_w_)) &&
    (attr.h_stride == 0 || attr.h_stride == static_cast<uint32_t>(input_h_));
  if (stride_contiguous) {
    attr.type = RKNN_TENSOR_UINT8;
    attr.fmt = RKNN_TENSOR_NHWC;
    attr.pass_through = 0;
    rknn_tensor_mem * mem = rknn_create_mem(*ctx, attr.size_with_stride);
    if (mem != nullptr) {
      if (mem->size >= input_buffer_.size() && rknn_set_io_mem(*ctx, mem, &attr) == RKNN_SUCC) {
        input_mem_ = mem;
      } else {
        rknn_destroy_mem(*ctx, mem);
      }
    }
  }
#endif

  outputs_.resize(static_cast<size_t>(n_output_));
  output_buffers_.resize(static_cast<size_t>(n_output_));
  for (int i = 0; i < n_output_; ++i) {
    rknn_tensor_attr out{};
    out.index = static_cast<uint32_t>(i);
    if (rknn_query(*ctx, RKNN_QUERY_OUTPUT_ATTR, &out, sizeof(out)) != RKNN_SUCC) {
      return false;
    }
    const bool is_float_type =
      (out.type == RKNN_TENSOR_FLOAT16 || out.type == RKNN_TENSOR_FLOAT32);
    if (out.n_dims != 4 || (out.type != RKNN_TENSOR_INT8 && !is_float_type)) {
      std::fprintf(stderr, "想定外の出力テンソル形式です: idx=%d n_dims=%u type=%d\n",
        i, out.n_dims, static_cast<int>(out.type));
      return false;
    }
    auto & tensor = outputs_[static_cast<size_t>(i)];
    tensor.index = i;
    tensor.channels = static_cast<int>(out.dims[1]);
    tensor.height = static_cast<int>(out.dims[2]);
    tensor.width = static_cast<int>(out.dims[3]);
    tensor.scale = out.scale;
    tensor.zp = out.zp;
    tensor.is_float = is_float_type;
    if (tensor.channels <= 0 || tensor.height <= 0 || tensor.width <= 0 ||
        (!is_float_type && (!std::isfinite(tensor.scale) || tensor.scale < 0.0F))) {
      return false;
    }
    if (!is_float_type) {
      for (int d = 0; d < 256; ++d) {
        tensor.exp_diff_lut[static_cast<size_t>(d)] =
          std::exp(-static_cast<float>(d) * out.scale);
      }
    }
    const size_t elem_size = is_float_type ? sizeof(float) : sizeof(int8_t);
    const size_t min_bytes =
      static_cast<size_t>(tensor.channels) * static_cast<size_t>(tensor.height) *
      static_cast<size_t>(tensor.width) * elem_size;
    const size_t alloc_bytes = std::max(min_bytes, static_cast<size_t>(out.size));
    output_buffers_[static_cast<size_t>(i)].resize(alloc_bytes);
  }
  for (int branch = 0; branch < kBranchCount; ++branch) {
    const size_t base_idx = static_cast<size_t>(branch * branch_stride_);
    const OutputTensor & reg = outputs_[base_idx];
    const OutputTensor & cls = outputs_[base_idx + 1];
    if (reg.channels != 4 * kDflBins || reg.height != cls.height || reg.width != cls.width) {
      std::fprintf(stderr, "RKNN 出力ブランチ %d の形状が不整合です\n", branch);
      return false;
    }
    // If any tensor in a hybrid-quantized branch is FP16/FP32, promote the whole branch to
    // want_float=1 so reg/cls/score_sum decode uniformly in float32.
    bool branch_float = reg.is_float || cls.is_float;
    if (branch_stride_ == 3 && outputs_[base_idx + 2].is_float) {
      branch_float = true;
    }
    if (branch_float) {
      for (int k = 0; k < branch_stride_; ++k) {
        auto & t = outputs_[base_idx + static_cast<size_t>(k)];
        t.is_float = true;
        const size_t need =
          static_cast<size_t>(t.channels) * static_cast<size_t>(t.height) *
          static_cast<size_t>(t.width) * sizeof(float);
        if (output_buffers_[base_idx + static_cast<size_t>(k)].size() < need) {
          output_buffers_[base_idx + static_cast<size_t>(k)].resize(need);
        }
      }
    }
  }

#ifdef HAVE_RKNN_MEM_SYNC
  // DMA zero-copy outputs for contiguous NCHW INT8 models (eliminates rknn_outputs_get memcpy).
  bool all_int8 = true;
  for (int i = 0; i < n_output_; ++i) {
    if (outputs_[static_cast<size_t>(i)].is_float) {
      all_int8 = false;
      break;
    }
  }
  if (all_int8) {
    std::vector<void *> cand_mems(static_cast<size_t>(n_output_), nullptr);
    bool zc_ok = true;
    for (int i = 0; i < n_output_; ++i) {
      rknn_tensor_attr out{};
      out.index = static_cast<uint32_t>(i);
      if (rknn_query(*ctx, RKNN_QUERY_OUTPUT_ATTR, &out, sizeof(out)) != RKNN_SUCC ||
          out.type != RKNN_TENSOR_INT8 || out.fmt != RKNN_TENSOR_NCHW ||
          (out.size_with_stride != 0 && out.size_with_stride != out.size))
      {
        zc_ok = false;
        break;
      }
      const size_t expected_bytes =
        static_cast<size_t>(outputs_[static_cast<size_t>(i)].channels) *
        static_cast<size_t>(outputs_[static_cast<size_t>(i)].height) *
        static_cast<size_t>(outputs_[static_cast<size_t>(i)].width);
      const uint32_t alloc_sz = std::max(out.size_with_stride, out.size);
      if (alloc_sz < expected_bytes) {
        zc_ok = false;
        break;
      }
      rknn_tensor_mem * mem = rknn_create_mem(*ctx, alloc_sz);
      if (mem == nullptr || rknn_set_io_mem(*ctx, mem, &out) != RKNN_SUCC) {
        if (mem != nullptr) {
          rknn_destroy_mem(*ctx, mem);
        }
        zc_ok = false;
        break;
      }
      cand_mems[static_cast<size_t>(i)] = mem;
    }
    if (zc_ok) {
      output_mems_ = std::move(cand_mems);
      zero_copy_outputs_ = true;
    } else {
      for (void * m : cand_mems) {
        if (m != nullptr) {
          rknn_destroy_mem(*ctx, static_cast<rknn_tensor_mem *>(m));
        }
      }
    }
  }
#endif
  return true;
}

void RknnYolo::DecodeScale(
  const OutputTensor & reg, const int8_t * reg_data,
  const OutputTensor & cls, const int8_t * cls_data,
  const OutputTensor * score_sum, const int8_t * score_sum_data,
  float logit_thres, std::vector<YoloBox> & boxes) const
{
  const int grid_h = cls.height;
  const int grid_w = cls.width;
  const int classes = cls.channels;
  if (grid_h <= 0 || grid_w <= 0 || classes <= 0 || classes > 65535 || !std::isfinite(logit_thres)) {
    return;
  }
  const size_t cells = static_cast<size_t>(grid_h) * static_cast<size_t>(grid_w);
  const float stride_x = static_cast<float>(input_w_) / static_cast<float>(grid_w);
  const float stride_y = static_cast<float>(input_h_) / static_cast<float>(grid_h);

  int8_t thres_i8 = -128;
  if (cls.scale > 0.0F) {
    const float raw_f = std::floor(logit_thres / cls.scale + static_cast<float>(cls.zp));
    if (raw_f > 127.0F) {
      return;
    }
    if (raw_f > -128.0F) {
      thres_i8 = static_cast<int8_t>(static_cast<int>(raw_f));
    }
  }

  thread_local std::vector<int8_t> max_raw;
  thread_local std::vector<uint16_t> best_cls;
  thread_local std::vector<uint8_t> active_flags;
  thread_local std::vector<size_t> active_cells;
  if (max_raw.size() < cells) {
    max_raw.resize(cells);
    best_cls.resize(cells);
    active_flags.assign(cells, 0);
  }
  active_cells.clear();
  struct ActiveFlagsGuard
  {
    std::vector<uint8_t> & flags;
    std::vector<size_t> & cells;
    bool clear_flags = false;
    ~ActiveFlagsGuard()
    {
      if (clear_flags) {
        for (const size_t idx : cells) {
          flags[idx] = 0;
        }
      }
      cells.clear();
    }
  } active_guard{active_flags, active_cells, false};

  // Prune empty cells in O(cells) using 9-output score_sum tensor (1x1xHxW) only when its
  // quantization ceiling covers logit_thres; otherwise fall back to contiguous cls_data scanning
  // instead of silently discarding the entire scale.
  int8_t sum_thres_i8 = -128;
  const bool use_score_sum =
    score_sum != nullptr && score_sum_data != nullptr &&
    score_sum->channels == 1 && score_sum->height == grid_h &&
    score_sum->width == grid_w &&
    CanPruneWithScoreSum(logit_thres, score_sum->zp, score_sum->scale, sum_thres_i8);

  if (use_score_sum) {

    for (size_t idx = 0; idx < cells; ++idx) {
      if (score_sum_data[idx] < sum_thres_i8) {
        continue;
      }
      int8_t best_v = -128;
      uint16_t best_c = 0;
      bool hit = false;
      for (int c = 0; c < classes; ++c) {
        const int8_t v = cls_data[static_cast<size_t>(c) * cells + idx];
        if (v >= thres_i8 && (!hit || v > best_v)) {
          best_v = v;
          best_c = static_cast<uint16_t>(c);
          hit = true;
        }
      }
      if (hit) {
        active_cells.push_back(idx);
        max_raw[idx] = best_v;
        best_cls[idx] = best_c;
      }
    }
  } else {
    active_guard.clear_flags = true;
    auto record_hit = [&](size_t idx, int8_t v, uint16_t cid) {
      if (!active_flags[idx]) {
        active_flags[idx] = 1;
        active_cells.push_back(idx);
        max_raw[idx] = v;
        best_cls[idx] = cid;
      } else if (v > max_raw[idx]) {
        max_raw[idx] = v;
        best_cls[idx] = cid;
      }
    };

    for (int c = 0; c < classes; ++c) {
      const int8_t * const row = cls_data + static_cast<size_t>(c) * cells;
      const uint16_t cid = static_cast<uint16_t>(c);
      size_t base = 0;
      for (; base + 32 <= cells; base += 32) {
        int8_t blk_max = row[base];
        for (size_t k = 1; k < 32; ++k) {
          const int8_t v = row[base + k];
          blk_max = v > blk_max ? v : blk_max;
        }
        if (blk_max >= thres_i8) {
          for (size_t k = 0; k < 32; ++k) {
            const int8_t v = row[base + k];
            if (v >= thres_i8) {
              record_hit(base + k, v, cid);
            }
          }
        }
      }
      for (; base < cells; ++base) {
        const int8_t v = row[base];
        if (v >= thres_i8) {
          record_hit(base, v, cid);
        }
      }
    }
  }

  if (active_cells.empty()) {
    return;
  }

  const auto & exp_lut = reg.exp_diff_lut;

  for (const size_t base : active_cells) {
    const float score = Dequant(max_raw[base], cls.zp, cls.scale);
    if (score < logit_thres) {
      continue;
    }

    float dist[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    for (int side = 0; side < 4; ++side) {
      int raw_vals[kDflBins];
      int raw_max = -128;
      const size_t side_offset = static_cast<size_t>(side * kDflBins);
      for (int bin = 0; bin < kDflBins; ++bin) {
        const int v = static_cast<int>(
          reg_data[(side_offset + static_cast<size_t>(bin)) * cells + base]);
        raw_vals[bin] = v;
        if (v > raw_max) {
          raw_max = v;
        }
      }
      // Exact softmax expectation using precomputed exp(-(raw_max - raw_v) * reg.scale) LUT.
      float sum = 0.0F;
      float weighted = 0.0F;
      for (int bin = 0; bin < kDflBins; ++bin) {
        const float e = exp_lut[static_cast<size_t>(raw_max - raw_vals[bin])];
        sum += e;
        weighted += e * static_cast<float>(bin);
      }
      dist[side] = sum > 0.0F ? (weighted / sum) : 0.0F;
    }

    const int gy = static_cast<int>(base / static_cast<size_t>(grid_w));
    const int gx = static_cast<int>(base % static_cast<size_t>(grid_w));
    YoloBox box;
    box.x0 = (static_cast<float>(gx) + 0.5F - dist[0]) * stride_x;
    box.y0 = (static_cast<float>(gy) + 0.5F - dist[1]) * stride_y;
    box.x1 = (static_cast<float>(gx) + 0.5F + dist[2]) * stride_x;
    box.y1 = (static_cast<float>(gy) + 0.5F + dist[3]) * stride_y;
    box.score = score;
    box.class_id = static_cast<int>(best_cls[base]);
    boxes.push_back(box);
  }
}

void RknnYolo::DecodeScaleFloat(
  const OutputTensor & reg, const float * reg_data,
  const OutputTensor & cls, const float * cls_data,
  const OutputTensor * score_sum, const float * score_sum_data,
  float logit_thres, std::vector<YoloBox> & boxes) const
{
  const int grid_h = cls.height;
  const int grid_w = cls.width;
  const int classes = cls.channels;
  if (grid_h <= 0 || grid_w <= 0 || classes <= 0 || classes > 65535 || !std::isfinite(logit_thres)) {
    return;
  }
  const size_t cells = static_cast<size_t>(grid_h) * static_cast<size_t>(grid_w);
  const float stride_x = static_cast<float>(input_w_) / static_cast<float>(grid_w);
  const float stride_y = static_cast<float>(input_h_) / static_cast<float>(grid_h);

  const bool use_score_sum =
    score_sum != nullptr && score_sum_data != nullptr &&
    score_sum->channels == 1 && score_sum->height == grid_h && score_sum->width == grid_w;

  for (size_t base = 0; base < cells; ++base) {
    if (use_score_sum && score_sum_data[base] < logit_thres) {
      continue;
    }
    float best_score = logit_thres;
    int best_c = -1;
    for (int c = 0; c < classes; ++c) {
      const float v = cls_data[static_cast<size_t>(c) * cells + base];
      if (v >= best_score && (best_c < 0 || v > best_score)) {
        best_score = v;
        best_c = c;
      }
    }
    if (best_c < 0) {
      continue;
    }

    float dist[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    for (int side = 0; side < 4; ++side) {
      float vals[kDflBins];
      const size_t side_offset = static_cast<size_t>(side * kDflBins);
      float vmax = reg_data[side_offset * cells + base];
      vals[0] = vmax;
      for (int bin = 1; bin < kDflBins; ++bin) {
        const float v = reg_data[(side_offset + static_cast<size_t>(bin)) * cells + base];
        vals[bin] = v;
        if (v > vmax) {
          vmax = v;
        }
      }
      float sum = 0.0F;
      float weighted = 0.0F;
      for (int bin = 0; bin < kDflBins; ++bin) {
        const float e = std::exp(vals[bin] - vmax);
        sum += e;
        weighted += e * static_cast<float>(bin);
      }
      dist[side] = sum > 0.0F ? (weighted / sum) : 0.0F;
    }

    const int gy = static_cast<int>(base / static_cast<size_t>(grid_w));
    const int gx = static_cast<int>(base % static_cast<size_t>(grid_w));
    YoloBox box;
    box.x0 = (static_cast<float>(gx) + 0.5F - dist[0]) * stride_x;
    box.y0 = (static_cast<float>(gy) + 0.5F - dist[1]) * stride_y;
    box.x1 = (static_cast<float>(gx) + 0.5F + dist[2]) * stride_x;
    box.y1 = (static_cast<float>(gy) + 0.5F + dist[3]) * stride_y;
    box.score = best_score;
    box.class_id = best_c;
    boxes.push_back(box);
  }
}

void RknnYolo::Nms(std::vector<YoloBox> & boxes, float iou_thres)
{
  if (boxes.size() <= 1) {
    return;
  }
  const float safe_iou = std::isfinite(iou_thres) ? std::clamp(iou_thres, 0.0F, 1.0F) : 0.45F;
  std::sort(
    boxes.begin(), boxes.end(),
    [](const YoloBox & a, const YoloBox & b) {return a.score > b.score;});

  const size_t n = boxes.size();
  thread_local std::vector<float> areas;
  thread_local std::vector<YoloBox> kept;
  thread_local std::vector<uint8_t> removed;
  areas.resize(n);
  kept.clear();
  kept.reserve(n);
  removed.assign(n, 0);

  for (size_t i = 0; i < n; ++i) {
    areas[i] = std::max(0.0F, boxes[i].x1 - boxes[i].x0) *
      std::max(0.0F, boxes[i].y1 - boxes[i].y0);
  }

  for (size_t i = 0; i < n; ++i) {
    if (removed[i]) {
      continue;
    }
    const YoloBox & bi = boxes[i];
    const float area_i = areas[i];
    kept.push_back(bi);
    for (size_t j = i + 1; j < n; ++j) {
      if (removed[j] || boxes[j].class_id != bi.class_id) {
        continue;
      }
      const YoloBox & bj = boxes[j];
      const float iw = std::min(bi.x1, bj.x1) - std::max(bi.x0, bj.x0);
      if (iw <= 0.0F) {
        continue;
      }
      const float ih = std::min(bi.y1, bj.y1) - std::max(bi.y0, bj.y0);
      if (ih <= 0.0F) {
        continue;
      }
      const float inter = iw * ih;
      const float uni = area_i + areas[j] - inter;
      if (uni > 0.0F && inter > safe_iou * uni) {
        removed[j] = 1;
      }
    }
  }
  boxes.assign(kept.begin(), kept.end());
}

std::vector<YoloBox> RknnYolo::Detect(
  const cv::Mat & image_bgr, float conf_thres, float iou_thres)
{
  std::vector<YoloBox> result;
  if (!ok_ || image_bgr.empty() || image_bgr.type() != CV_8UC3 || input_w_ <= 0 || input_h_ <= 0) {
    return result;
  }
  const float safe_conf = std::isfinite(conf_thres) ? conf_thres : 0.25F;
  const float safe_iou = std::isfinite(iou_thres) ? std::clamp(iou_thres, 0.0F, 1.0F) : 0.45F;
  const auto start = std::chrono::steady_clock::now();

  const double scale = std::min(
    static_cast<double>(input_w_) / static_cast<double>(image_bgr.cols),
    static_cast<double>(input_h_) / static_cast<double>(image_bgr.rows));
  const int new_w = std::clamp(
    RoundHalfToEven(static_cast<double>(image_bgr.cols) * scale), 1, input_w_);
  const int new_h = std::clamp(
    RoundHalfToEven(static_cast<double>(image_bgr.rows) * scale), 1, input_h_);
  const int pad_x = (input_w_ - new_w) / 2;
  const int pad_y = (input_h_ - new_h) / 2;

#ifdef HAVE_RKNN_MEM_SYNC
  uint8_t * input_ptr = (input_mem_ != nullptr)
    ? static_cast<uint8_t *>(static_cast<rknn_tensor_mem *>(input_mem_)->virt_addr)
    : reinterpret_cast<uint8_t *>(input_buffer_.data());
#else
  uint8_t * input_ptr = reinterpret_cast<uint8_t *>(input_buffer_.data());
#endif
  cv::Mat rgb_canvas(input_h_, input_w_, CV_8UC3, input_ptr);
  // Only fill letterbox border strips when source dimensions change; ROI overwrites interior.
  if (image_bgr.cols != last_pad_src_w_ || image_bgr.rows != last_pad_src_h_) {
    const cv::Scalar pad_scalar = cv::Scalar::all(kPadValue);
    const int bottom_h = input_h_ - (pad_y + new_h);
    const int right_w = input_w_ - (pad_x + new_w);
    if (pad_y > 0) {
      rgb_canvas(cv::Rect(0, 0, input_w_, pad_y)).setTo(pad_scalar);
    }
    if (bottom_h > 0) {
      rgb_canvas(cv::Rect(0, pad_y + new_h, input_w_, bottom_h)).setTo(pad_scalar);
    }
    if (pad_x > 0) {
      rgb_canvas(cv::Rect(0, pad_y, pad_x, new_h)).setTo(pad_scalar);
    }
    if (right_w > 0) {
      rgb_canvas(cv::Rect(pad_x + new_w, pad_y, right_w, new_h)).setTo(pad_scalar);
    }
    last_pad_src_w_ = image_bgr.cols;
    last_pad_src_h_ = image_bgr.rows;
  }

  cv::Mat dst_roi = rgb_canvas(cv::Rect(pad_x, pad_y, new_w, new_h));
  bool preprocessed = false;
#ifdef HAVE_LIBRGA
  if (pad_x == 0 && new_w == input_w_) {
    preprocessed = TryRgaResizeBgrToRgb(image_bgr, dst_roi);
  }
#endif
  if (!preprocessed) {
    if (new_w == image_bgr.cols && new_h == image_bgr.rows) {
      cv::cvtColor(image_bgr, dst_roi, cv::COLOR_BGR2RGB);
    } else {
      thread_local cv::Mat resized_bgr;
      cv::resize(image_bgr, resized_bgr, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
      cv::cvtColor(resized_bgr, dst_roi, cv::COLOR_BGR2RGB);
    }
  }

  auto * ctx = static_cast<rknn_context *>(ctx_);
  rknn_input input{};
  input.index = 0;
  input.type = RKNN_TENSOR_UINT8;
  input.size = static_cast<uint32_t>(input_buffer_.size());
  input.fmt = RKNN_TENSOR_NHWC;
  input.buf = input_buffer_.data();
  input.pass_through = 0;

  std::array<rknn_output, kBranchCount * 3> outputs{};
  if (!zero_copy_outputs_) {
    for (int i = 0; i < n_output_; ++i) {
      const size_t idx = static_cast<size_t>(i);
      outputs[idx].index = static_cast<uint32_t>(i);
      outputs[idx].want_float = outputs_[idx].is_float ? 1 : 0;
      outputs[idx].is_prealloc = 1;
      outputs[idx].buf = output_buffers_[idx].data();
      outputs[idx].size = static_cast<uint32_t>(output_buffers_[idx].size());
    }
  }

  bool input_ok = false;
#ifdef HAVE_RKNN_MEM_SYNC
  if (input_mem_ != nullptr) {
    input_ok = rknn_mem_sync(
      *ctx, static_cast<rknn_tensor_mem *>(input_mem_), RKNN_MEMORY_SYNC_TO_DEVICE) == RKNN_SUCC;
  } else {
    input_ok = rknn_inputs_set(*ctx, 1, &input) == RKNN_SUCC;
  }
#else
  input_ok = rknn_inputs_set(*ctx, 1, &input) == RKNN_SUCC;
#endif
  if (!input_ok || rknn_run(*ctx, nullptr) != RKNN_SUCC) {
    return result;
  }

  bool output_ok = true;
#ifdef HAVE_RKNN_MEM_SYNC
  if (zero_copy_outputs_) {
    for (int i = 0; i < n_output_; ++i) {
      const size_t idx = static_cast<size_t>(i);
      auto * mem = static_cast<rknn_tensor_mem *>(output_mems_[idx]);
      if (rknn_mem_sync(*ctx, mem, RKNN_MEMORY_SYNC_FROM_DEVICE) != RKNN_SUCC) {
        output_ok = false;
        break;
      }
      outputs[idx].buf = mem->virt_addr;
      outputs[idx].size = mem->size;
    }
  } else {
    output_ok =
      rknn_outputs_get(*ctx, static_cast<uint32_t>(n_output_), outputs.data(), nullptr) == RKNN_SUCC;
  }
#else
  output_ok =
    rknn_outputs_get(*ctx, static_cast<uint32_t>(n_output_), outputs.data(), nullptr) == RKNN_SUCC;
#endif
  if (!output_ok) {
    return result;
  }

  result.reserve(64);
  const bool has_score_sum = (branch_stride_ == 3);
  for (int branch = 0; branch < kBranchCount; ++branch) {
    const size_t base_idx = static_cast<size_t>(branch * branch_stride_);
    const OutputTensor & reg = outputs_[base_idx];
    const OutputTensor & cls = outputs_[base_idx + 1];
    const size_t elem_size = reg.is_float ? sizeof(float) : sizeof(int8_t);
    const size_t reg_bytes = static_cast<size_t>(reg.channels) * reg.height * reg.width * elem_size;
    const size_t cls_bytes = static_cast<size_t>(cls.channels) * cls.height * cls.width * elem_size;
    if (outputs[base_idx].buf == nullptr || outputs[base_idx + 1].buf == nullptr ||
        outputs[base_idx].size < reg_bytes || outputs[base_idx + 1].size < cls_bytes) {
      continue;
    }
    const OutputTensor * sum_tensor = nullptr;
    const void * sum_buf = nullptr;
    if (has_score_sum) {
      const OutputTensor & cand = outputs_[base_idx + 2];
      const size_t sum_bytes =
        static_cast<size_t>(cand.channels) * cand.height * cand.width * elem_size;
      if (outputs[base_idx + 2].buf != nullptr && outputs[base_idx + 2].size >= sum_bytes) {
        sum_tensor = &cand;
        sum_buf = outputs[base_idx + 2].buf;
      }
    }
    if (reg.is_float) {
      DecodeScaleFloat(
        reg, static_cast<const float *>(outputs[base_idx].buf),
        cls, static_cast<const float *>(outputs[base_idx + 1].buf),
        sum_tensor, static_cast<const float *>(sum_buf), safe_conf, result);
    } else {
      DecodeScale(
        reg, static_cast<const int8_t *>(outputs[base_idx].buf),
        cls, static_cast<const int8_t *>(outputs[base_idx + 1].buf),
        sum_tensor, static_cast<const int8_t *>(sum_buf), safe_conf, result);
    }
  }


  const float inv_scale = static_cast<float>(1.0 / scale);
  const float max_w = static_cast<float>(image_bgr.cols);
  const float max_h = static_cast<float>(image_bgr.rows);
  size_t write_idx = 0;
  for (size_t i = 0; i < result.size(); ++i) {
    YoloBox box = result[i];
    box.x0 = std::clamp((box.x0 - static_cast<float>(pad_x)) * inv_scale, 0.0F, max_w);
    box.x1 = std::clamp((box.x1 - static_cast<float>(pad_x)) * inv_scale, 0.0F, max_w);
    box.y0 = std::clamp((box.y0 - static_cast<float>(pad_y)) * inv_scale, 0.0F, max_h);
    box.y1 = std::clamp((box.y1 - static_cast<float>(pad_y)) * inv_scale, 0.0F, max_h);
    if (box.x1 > box.x0 && box.y1 > box.y0) {
      result[write_idx++] = box;
    }
  }
  result.resize(write_idx);

  Nms(result, safe_iou);

  last_infer_ms_.store(
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(),
    std::memory_order_relaxed);
  return result;
}

RknnYoloPool::RknnYoloPool(const std::string & model_path, int workers, int input_size)
{
  const int count = std::clamp(workers, 1, 3);
  static constexpr int kCoreMasks[3] = {1, 2, 4};  // CORE_0, CORE_1, CORE_2
  workers_.reserve(static_cast<size_t>(count));
  for (int i = 0; i < count; ++i) {
    const int mask = (count == 1) ? 0 : kCoreMasks[i];
    auto inst = std::make_unique<RknnYolo>(model_path, input_size, mask);
    if (!inst->ok()) {
      workers_.clear();
      return;
    }
    workers_.push_back(std::move(inst));
  }
}

std::vector<YoloBox> RknnYoloPool::DetectOnWorker(
  size_t worker_idx, const cv::Mat & image_bgr, float conf_thres, float iou_thres)
{
  if (workers_.empty()) {
    return {};
  }
  auto & worker = *workers_[worker_idx % workers_.size()];
  auto boxes = worker.Detect(image_bgr, conf_thres, iou_thres);
  last_infer_ms_.store(worker.last_infer_ms(), std::memory_order_relaxed);
  return boxes;
}

std::vector<YoloBox> RknnYoloPool::Detect(
  const cv::Mat & image_bgr, float conf_thres, float iou_thres)
{
  return DetectOnWorker(0, image_bgr, conf_thres, iou_thres);
}

}  // namespace umeonigiri_vision
