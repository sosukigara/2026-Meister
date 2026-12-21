#include "umeonigiri_vision/rknn_fastsam.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <rknn_api.h>

namespace umeonigiri_vision
{
namespace
{

constexpr int kPadValue = 114;

inline float Dequant(int8_t v, int zp, float scale)
{
  return (static_cast<float>(v) - static_cast<float>(zp)) * scale;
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

}  // namespace

RknnFastSam::RknnFastSam(const std::string & model_path, int core_mask)
{
  if (model_path.empty()) {
    return;
  }
  ok_ = Load(model_path, core_mask) && QueryShapes();
}

RknnFastSam::~RknnFastSam()
{
  if (ctx_ != nullptr) {
    rknn_destroy(*static_cast<rknn_context *>(ctx_));
    delete static_cast<rknn_context *>(ctx_);
  }
}

bool RknnFastSam::Load(const std::string & model_path, int core_mask)
{
  FILE * file = std::fopen(model_path.c_str(), "rb");
  if (file == nullptr) {
    std::fprintf(stderr, "FastSAM RKNN モデルを開けません: %s\n", model_path.c_str());
    return false;
  }
  std::fseek(file, 0, SEEK_END);
  const long size = std::ftell(file);
  if (size <= 0) {
    std::fclose(file);
    std::fprintf(stderr, "FastSAM RKNN モデルサイズが不正です: %ld\n", size);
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
    delete ctx;
    return false;
  }
  if (core_mask != 0) {
    const int ret = rknn_set_core_mask(*ctx, ToRknnCoreMask(core_mask));
    if (ret != RKNN_SUCC) {
      std::fprintf(stderr, "FastSAM rknn_set_core_mask(%d) 失敗: %d (AUTOで継続)\n", core_mask, ret);
    }
  }
  ctx_ = ctx;
  return true;
}

bool RknnFastSam::QueryShapes()
{
  auto * ctx = static_cast<rknn_context *>(ctx_);
  rknn_input_output_num io_num{};
  if (rknn_query(*ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num)) != RKNN_SUCC) {
    return false;
  }
  if (io_num.n_input != 1 || io_num.n_output < 2) {
    return false;
  }
  n_output_ = static_cast<int>(io_num.n_output);

  rknn_tensor_attr in_attr{};
  in_attr.index = 0;
  if (rknn_query(*ctx, RKNN_QUERY_INPUT_ATTR, &in_attr, sizeof(in_attr)) != RKNN_SUCC) {
    return false;
  }
  if (in_attr.n_dims < 4) {
    return false;
  }
  int input_h = 0;
  int input_w = 0;
  if (in_attr.fmt == RKNN_TENSOR_NCHW) {
    input_h = static_cast<int>(in_attr.dims[2]);
    input_w = static_cast<int>(in_attr.dims[3]);
  } else {
    input_h = static_cast<int>(in_attr.dims[1]);
    input_w = static_cast<int>(in_attr.dims[2]);
  }
  if (input_h <= 0 || input_w <= 0) {
    std::fprintf(stderr, "FastSAM RKNN 入力形状が不正です: %dx%d\n", input_w, input_h);
    return false;
  }
  input_w_ = input_w;
  input_h_ = input_h;
  input_size_ = std::max(input_w_, input_h_);
  input_buffer_.resize(static_cast<size_t>(input_w_) * static_cast<size_t>(input_h_) * 3U);

  // Locate prototype mask tensor [1, 32, H/4, W/4].
  for (int i = n_output_ - 1; i >= 0; --i) {
    rknn_tensor_attr out{};
    out.index = static_cast<uint32_t>(i);
    if (rknn_query(*ctx, RKNN_QUERY_OUTPUT_ATTR, &out, sizeof(out)) != RKNN_SUCC) {
      return false;
    }
    if (out.n_dims == 4 && out.fmt == RKNN_TENSOR_NCHW && out.type == RKNN_TENSOR_INT8 &&
        out.dims[1] == 32 && out.dims[2] >= 40 && out.dims[3] >= 40) {
      if (!std::isfinite(out.scale) || out.scale <= 0.0F) {
        return false;
      }
      proto_idx_ = i;
      proto_c_ = static_cast<int>(out.dims[1]);
      proto_h_ = static_cast<int>(out.dims[2]);
      proto_w_ = static_cast<int>(out.dims[3]);
      proto_scale_ = out.scale;
      proto_zp_ = out.zp;
      break;
    }
  }
  return proto_idx_ >= 0;
}

bool RknnFastSam::SegmentBestMask(
  const cv::Mat & image_bgr, const cv::Rect & roi, cv::Mat & mask_out, float conf_thres)
{
  if (!ok_ || image_bgr.empty() || image_bgr.type() != CV_8UC3 ||
      input_w_ <= 0 || input_h_ <= 0 || proto_idx_ < 0 || proto_idx_ >= n_output_ ||
      proto_c_ <= 0 || proto_h_ <= 0 || proto_w_ <= 0) {
    return false;
  }

  const double scale = std::min(
    static_cast<double>(input_w_) / static_cast<double>(image_bgr.cols),
    static_cast<double>(input_h_) / static_cast<double>(image_bgr.rows));
  const int new_w = std::clamp(
    static_cast<int>(std::nearbyint(image_bgr.cols * scale)), 1, input_w_);
  const int new_h = std::clamp(
    static_cast<int>(std::nearbyint(image_bgr.rows * scale)), 1, input_h_);
  const int pad_x = (input_w_ - new_w) / 2;
  const int pad_y = (input_h_ - new_h) / 2;

  cv::Mat rgb_canvas(
    input_h_, input_w_, CV_8UC3, reinterpret_cast<uint8_t *>(input_buffer_.data()));
  rgb_canvas.setTo(cv::Scalar::all(kPadValue));
  cv::resize(image_bgr, resized_buf_, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
  cv::cvtColor(resized_buf_, rgb_canvas(cv::Rect(pad_x, pad_y, new_w, new_h)), cv::COLOR_BGR2RGB);

  auto * ctx = static_cast<rknn_context *>(ctx_);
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
    rknn_outputs_get(*ctx, static_cast<uint32_t>(n_output_), outputs.data(), nullptr) != RKNN_SUCC)
  {
    return false;
  }

  struct OutputsReleaseGuard {
    rknn_context ctx;
    uint32_t count;
    rknn_output * ptr;
    bool released{false};
    void release() {
      if (!released) {
        released = true;
        rknn_outputs_release(ctx, count, ptr);
      }
    }
    ~OutputsReleaseGuard() { release(); }
  } outputs_guard{*ctx, static_cast<uint32_t>(n_output_), outputs.data()};

  // Synthesize foreground mask weighted by prototype activations at ROI center.
  const size_t plane = static_cast<size_t>(proto_h_) * static_cast<size_t>(proto_w_);
  const size_t required_proto_bytes = static_cast<size_t>(proto_c_) * plane;
  const auto & proto_out = outputs[static_cast<size_t>(proto_idx_)];
  const auto * proto = static_cast<const int8_t *>(proto_out.buf);
  if (proto == nullptr || proto_out.size < required_proto_bytes) {
    return false;
  }

  const cv::Rect target = roi.empty()
    ? cv::Rect(image_bgr.cols / 4, image_bgr.rows / 4, image_bgr.cols / 2, image_bgr.rows / 2)
    : (roi & cv::Rect(0, 0, image_bgr.cols, image_bgr.rows));
  if (target.empty()) {
    return false;
  }
  // Average prototypes across an inner ROI core and subtract border background prototypes
  // to avoid single-pixel failure on specular highlights, shadows, or labels.
  const float to_proto_x = static_cast<float>(proto_w_) / static_cast<float>(input_w_);
  const float to_proto_y = static_cast<float>(proto_h_) / static_cast<float>(input_h_);
  const int rx0 = std::clamp(
    static_cast<int>((target.x * static_cast<float>(scale) + pad_x) * to_proto_x), 0, proto_w_ - 1);
  const int ry0 = std::clamp(
    static_cast<int>((target.y * static_cast<float>(scale) + pad_y) * to_proto_y), 0, proto_h_ - 1);
  const int rx1 = std::clamp(
    static_cast<int>(((target.x + target.width) * static_cast<float>(scale) + pad_x) * to_proto_x),
    rx0, proto_w_ - 1);
  const int ry1 = std::clamp(
    static_cast<int>(((target.y + target.height) * static_cast<float>(scale) + pad_y) * to_proto_y),
    ry0, proto_h_ - 1);

  const int pcx = (rx0 + rx1) / 2;
  const int pcy = (ry0 + ry1) / 2;
  const int core_rx = std::max(1, (rx1 - rx0) / 6);
  const int core_ry = std::max(1, (ry1 - ry0) / 6);
  const int cx0 = std::max(rx0, pcx - core_rx);
  const int cx1 = std::min(rx1, pcx + core_rx);
  const int cy0 = std::max(ry0, pcy - core_ry);
  const int cy1 = std::min(ry1, pcy + core_ry);

  weights_buf_.assign(static_cast<size_t>(proto_c_), 0.0F);
  const int core_cnt = (cx1 - cx0 + 1) * (cy1 - cy0 + 1);
  const bool has_border = (rx1 - rx0 >= 3 && ry1 - ry0 >= 3);
  for (int c = 0; c < proto_c_; ++c) {
    const int8_t * p_plane = proto + static_cast<size_t>(c) * plane;
    float fg_sum = 0.0F;
    for (int y = cy0; y <= cy1; ++y) {
      const size_t row = static_cast<size_t>(y) * proto_w_;
      for (int x = cx0; x <= cx1; ++x) {
        fg_sum += Dequant(p_plane[row + static_cast<size_t>(x)], proto_zp_, proto_scale_);
      }
    }
    const float fg_mean = fg_sum / static_cast<float>(std::max(1, core_cnt));
    float bg_mean = 0.0F;
    if (has_border) {
      float bg_sum = 0.0F;
      int bg_cnt = 0;
      const size_t top_row = static_cast<size_t>(ry0) * proto_w_;
      const size_t bot_row = static_cast<size_t>(ry1) * proto_w_;
      for (int x = rx0; x <= rx1; ++x) {
        bg_sum += Dequant(p_plane[top_row + static_cast<size_t>(x)], proto_zp_, proto_scale_);
        bg_sum += Dequant(p_plane[bot_row + static_cast<size_t>(x)], proto_zp_, proto_scale_);
        bg_cnt += 2;
      }
      for (int y = ry0 + 1; y < ry1; ++y) {
        const size_t row = static_cast<size_t>(y) * proto_w_;
        bg_sum += Dequant(p_plane[row + static_cast<size_t>(rx0)], proto_zp_, proto_scale_);
        bg_sum += Dequant(p_plane[row + static_cast<size_t>(rx1)], proto_zp_, proto_scale_);
        bg_cnt += 2;
      }
      bg_mean = bg_sum / static_cast<float>(std::max(1, bg_cnt));
    }
    weights_buf_[static_cast<size_t>(c)] = fg_mean - 0.5F * bg_mean;
  }

  // Fold proto_scale_ and proto_zp_ outside the pixel loop and avoid 25,600 expf() calls.
  const float prob_thres = std::isfinite(conf_thres)
    ? std::clamp(conf_thres, 0.01F, 0.99F) : 0.55F;
  const float logit_thresh = std::log(prob_thres / (1.0F - prob_thres));
  float zp_bias = 0.0F;
  scaled_w_buf_.resize(static_cast<size_t>(proto_c_));
  for (int c = 0; c < proto_c_; ++c) {
    scaled_w_buf_[static_cast<size_t>(c)] = weights_buf_[static_cast<size_t>(c)] * proto_scale_;
    zp_bias -= scaled_w_buf_[static_cast<size_t>(c)] * static_cast<float>(proto_zp_);
  }

  // Compute target ROI bounds in prototype space before accumulation so we only evaluate
  // prototype dot-products inside the ROI (4x-16x fewer MACs with identical logits).
  const int roi_px0 = std::clamp(rx0 - 1, 0, proto_w_ - 1);
  const int roi_py0 = std::clamp(ry0 - 1, 0, proto_h_ - 1);
  const int roi_px1 = std::clamp(rx1 + 1, roi_px0, proto_w_ - 1);
  const int roi_py1 = std::clamp(ry1 + 1, roi_py0, proto_h_ - 1);
  const int roi_pw = roi_px1 - roi_px0 + 1;
  const int roi_ph = roi_py1 - roi_py0 + 1;

  proto_logits_buf_.create(roi_ph, roi_pw, CV_32FC1);
  CV_Assert(proto_logits_buf_.isContinuous());
  proto_logits_buf_.setTo(cv::Scalar(zp_bias));
  for (int c = 0; c < proto_c_; ++c) {
    const float w_c = scaled_w_buf_[static_cast<size_t>(c)];
    const int8_t * p_plane = proto + static_cast<size_t>(c) * plane;
    for (int ry = 0; ry < roi_ph; ++ry) {
      const int8_t * src_row = p_plane + static_cast<size_t>(roi_py0 + ry) * static_cast<size_t>(proto_w_) + roi_px0;
      float * dst_row = proto_logits_buf_.ptr<float>(ry);
      for (int rx = 0; rx < roi_pw; ++rx) {
        dst_row[rx] += w_c * static_cast<float>(src_row[rx]);
      }
    }
  }

  outputs_guard.release();

  // Direct ROI bilinear upsample in float logit space (avoids full-frame 2-stage resize
  // and cuts postprocess CPU & memory bandwidth by >10x for small grasp targets).
  const cv::Mat & proto_sub = proto_logits_buf_;

  // Map cropped prototype rect back to unclamped source image coordinates first so letterbox
  // padding outside [0, cols)x[0, rows) is cropped after upsampling instead of shifting border masks.
  const double inv_to_proto_x = static_cast<double>(input_w_) / static_cast<double>(proto_w_);
  const double inv_to_proto_y = static_cast<double>(input_h_) / static_cast<double>(proto_h_);
  const int raw_sx0 = static_cast<int>(std::floor((roi_px0 * inv_to_proto_x - pad_x) / scale));
  const int raw_sy0 = static_cast<int>(std::floor((roi_py0 * inv_to_proto_y - pad_y) / scale));
  const int raw_sx1 = std::max(
    raw_sx0 + 1,
    static_cast<int>(std::ceil(((roi_px1 + 1) * inv_to_proto_x - pad_x) / scale)));
  const int raw_sy1 = std::max(
    raw_sy0 + 1,
    static_cast<int>(std::ceil(((roi_py1 + 1) * inv_to_proto_y - pad_y) / scale)));

  cv::resize(
    proto_sub, sub_logits_buf_, cv::Size(raw_sx1 - raw_sx0, raw_sy1 - raw_sy0),
    0, 0, cv::INTER_LINEAR);
  cv::compare(sub_logits_buf_, logit_thresh, sub_mask_buf_, cv::CMP_GE);

  mask_out.create(image_bgr.size(), CV_8UC1);
  mask_out.setTo(0);
  const int dst_x0 = std::clamp(raw_sx0, 0, image_bgr.cols);
  const int dst_y0 = std::clamp(raw_sy0, 0, image_bgr.rows);
  const int dst_x1 = std::clamp(raw_sx1, 0, image_bgr.cols);
  const int dst_y1 = std::clamp(raw_sy1, 0, image_bgr.rows);
  if (dst_x1 <= dst_x0 || dst_y1 <= dst_y0) {
    return false;
  }
  const cv::Rect src_crop(dst_x0 - raw_sx0, dst_y0 - raw_sy0, dst_x1 - dst_x0, dst_y1 - dst_y0);
  const cv::Rect dst_rect(dst_x0, dst_y0, dst_x1 - dst_x0, dst_y1 - dst_y0);
  const cv::Mat cropped = sub_mask_buf_(src_crop);
  cropped.copyTo(mask_out(dst_rect));
  return cv::countNonZero(cropped) > 0;
}

}  // namespace umeonigiri_vision
