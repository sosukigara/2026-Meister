#ifndef MEISTER_VISION__RKNN_SCORE_SUM_GUARD_HPP_
#define MEISTER_VISION__RKNN_SCORE_SUM_GUARD_HPP_

#include <cmath>
#include <cstdint>

namespace umeonigiri_vision
{

// Returns true iff the 9-output RKNN score_sum tensor has enough quantization headroom
// to prune cells below logit_thres without dropping valid detections.
// When score_sum saturates below logit_thres (e.g. yolov8n-zoo 80x80 max=0.017, 40x40 max=0.038),
// sum_raw_f > 127.0F: callers MUST fall back to scanning cls_data directly rather than aborting
// the entire scale.
inline bool CanPruneWithScoreSum(
  float logit_thres, int zp, float scale, int8_t & out_thres_i8)
{
  if (!std::isfinite(logit_thres) || !std::isfinite(scale) || scale <= 0.0F) {
    return false;
  }
  const float sum_raw_f =
    std::floor(logit_thres / scale + static_cast<float>(zp));
  if (!std::isfinite(sum_raw_f) || sum_raw_f > 127.0F) {
    return false;
  }
  out_thres_i8 = (sum_raw_f > -128.0F)
    ? static_cast<int8_t>(static_cast<int>(sum_raw_f))
    : static_cast<int8_t>(-128);
  return true;
}
inline bool CanUseFloatScoreSum(
  bool originally_quantized, float logit_thres, int zp, float scale)
{
  if (!originally_quantized) return true;
  int8_t ignored_threshold = 0;
  return CanPruneWithScoreSum(logit_thres, zp, scale, ignored_threshold);
}

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__RKNN_SCORE_SUM_GUARD_HPP_
