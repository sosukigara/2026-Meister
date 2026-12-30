// SPDX-License-Identifier: MIT
// Adaptive low-light / low-contrast enhancement for inference frames.
// Normal well-lit frames are bypassed in <0.1 ms with zero buffer copies.
#ifndef MEISTER_VISION__IMAGE_ENHANCER_HPP_
#define MEISTER_VISION__IMAGE_ENHANCER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace umeonigiri_vision
{

struct LowLightConfig
{
  bool enabled = true;
  float dark_luma_thres = 75.0F;         // Mean luma below this triggers adaptive gamma brightening
  float target_luma = 112.0F;            // Target brightness when lifting dark scenes
  float low_contrast_std_thres = 28.0F;  // Luma stddev below this triggers mild Y-channel CLAHE
  float min_gamma = 1.05F;
  float max_gamma = 1.75F;
  double clahe_clip_limit = 1.8;
  int sample_step = 16;                  // Subsampling stride for fast scene statistics (<0.1 ms)
};

struct LumaStats
{
  float mean = 0.0F;
  float stddev = 0.0F;
  bool valid = false;
};

inline LumaStats EstimateLumaStats(const cv::Mat & bgr, int step = 16)
{
  LumaStats stats{};
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    return stats;
  }
  const int safe_step = std::max(1, step);
  double sum = 0.0;
  double sum_sq = 0.0;
  int count = 0;
  for (int y = safe_step / 2; y < bgr.rows; y += safe_step) {
    const uint8_t * row = bgr.ptr<uint8_t>(y);
    for (int x = safe_step / 2; x < bgr.cols; x += safe_step) {
      const float b = static_cast<float>(row[x * 3]);
      const float g = static_cast<float>(row[x * 3 + 1]);
      const float r = static_cast<float>(row[x * 3 + 2]);
      // BT.601 integer-friendly luminance approximation
      const float luma = 0.114F * b + 0.587F * g + 0.299F * r;
      sum += luma;
      sum_sq += luma * luma;
      ++count;
    }
  }
  if (count == 0) {
    return stats;
  }
  const double mean = sum / static_cast<double>(count);
  const double var = std::max(0.0, (sum_sq / static_cast<double>(count)) - mean * mean);
  stats.mean = static_cast<float>(mean);
  stats.stddev = static_cast<float>(std::sqrt(var));
  stats.valid = true;
  return stats;
}

inline cv::Mat BuildGammaLut(float gamma)
{
  const float safe_gamma = std::isfinite(gamma) ? std::clamp(gamma, 0.2F, 4.0F) : 1.0F;
  const float inv_gamma = 1.0F / safe_gamma;
  cv::Mat lut(1, 256, CV_8UC1);
  uint8_t * ptr = lut.ptr<uint8_t>(0);
  for (int i = 0; i < 256; ++i) {
    const float v = std::pow(static_cast<float>(i) / 255.0F, inv_gamma) * 255.0F;
    ptr[i] = static_cast<uint8_t>(std::clamp(std::lround(v), 0L, 255L));
  }
  return lut;
}

// Returns true if enhancement was written into `out`, or false if bypassed (caller should use `bgr`).
inline bool EnhanceLowLightIfNeeded(
  const cv::Mat & bgr, cv::Mat & out, const LowLightConfig & cfg = LowLightConfig{})
{
  if (!cfg.enabled || bgr.empty() || bgr.type() != CV_8UC3) {
    return false;
  }
  const LumaStats stats = EstimateLumaStats(bgr, cfg.sample_step);
  if (!stats.valid) {
    return false;
  }
  const bool is_dark = (stats.mean < cfg.dark_luma_thres);
  const bool is_low_contrast = (stats.stddev < cfg.low_contrast_std_thres);
  if (!is_dark && !is_low_contrast) {
    return false;
  }

  if (is_dark) {
    // Solve mean^(1/gamma) = target so very dark frames receive stronger lift, capped at max_gamma.
    const float norm_mean = std::clamp(stats.mean / 255.0F, 0.04F, 0.90F);
    const float norm_target = std::clamp(cfg.target_luma / 255.0F, norm_mean + 0.05F, 0.85F);
    const float raw_gamma = std::log(norm_mean) / std::log(norm_target);
    const float gamma = std::clamp(raw_gamma, cfg.min_gamma, cfg.max_gamma);

    // Cache quantized gamma LUT (0.05 step) to avoid calling powf() 256 times per dark frame.
    thread_local int cached_bucket = -1;
    thread_local cv::Mat cached_lut;
    const int bucket = static_cast<int>(std::lround(gamma * 20.0F));
    if (bucket != cached_bucket || cached_lut.empty()) {
      cached_lut = BuildGammaLut(static_cast<float>(bucket) / 20.0F);
      cached_bucket = bucket;
    }
    cv::LUT(bgr, cached_lut, out);
  } else {
    bgr.copyTo(out);
  }

  if (is_low_contrast && cfg.clahe_clip_limit > 0.0) {
    // YCrCb Y-channel CLAHE avoids Lab float-like conversion cost on RK3588 while keeping hue intact.
    thread_local cv::Mat ycrcb;
    thread_local cv::Ptr<cv::CLAHE> clahe;
    thread_local double cached_clip = -1.0;
    if (!clahe || std::abs(cached_clip - cfg.clahe_clip_limit) > 1e-6) {
      clahe = cv::createCLAHE(cfg.clahe_clip_limit, cv::Size(8, 8));
      cached_clip = cfg.clahe_clip_limit;
    }
    cv::cvtColor(out, ycrcb, cv::COLOR_BGR2YCrCb);
    std::array<cv::Mat, 3> channels;
    cv::split(ycrcb, channels.data());
    clahe->apply(channels[0], channels[0]);
    cv::merge(channels.data(), 3, ycrcb);
    cv::cvtColor(ycrcb, out, cv::COLOR_YCrCb2BGR);
  }
  return true;
}

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__IMAGE_ENHANCER_HPP_
