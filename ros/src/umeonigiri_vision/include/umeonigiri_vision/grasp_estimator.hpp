// SPDX-License-Identifier: MIT
// Grasp contour/orientation estimation with Lab border-background foreground separation
// (with Otsu and Canny fallbacks) and 180-degree-periodic grasp pose smoothing.
#ifndef MEISTER_VISION__GRASP_ESTIMATOR_HPP_
#define MEISTER_VISION__GRASP_ESTIMATOR_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_vision/rknn_yolo.hpp"

namespace umeonigiri_vision
{

// Min/max contour area ratio within ROI to reject noise and full-frame background.
constexpr float kMinGraspContourRatio = 0.12F;
constexpr float kMaxGraspContourRatio = 0.95F;

struct GraspTarget
{
  cv::Point2f center;
  cv::Size2f size;
  float angle_deg = 0.0F;
  cv::RotatedRect rect;
};

inline float NormalizeGraspAngleDeg(float angle_deg) noexcept
{
  if (!std::isfinite(angle_deg)) {
    return 0.0F;
  }
  while (angle_deg <= -90.0F) {
    angle_deg += 180.0F;
  }
  while (angle_deg > 90.0F) {
    angle_deg -= 180.0F;
  }
  return angle_deg;
}

inline bool ExtractBestGraspFromMask(
  const cv::Mat & binary, int x0, int y0, float roi_area, GraspTarget & out)
{
  if (binary.empty() || binary.type() != CV_8UC1 ||
      !std::isfinite(roi_area) || roi_area <= 0.0F) {
    return false;
  }
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  const std::vector<cv::Point> * best = nullptr;
  double best_area = 0.0;
  for (const auto & contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < roi_area * kMinGraspContourRatio || area > roi_area * kMaxGraspContourRatio) {
      continue;
    }
    if (best == nullptr || area > best_area) {
      best = &contour;
      best_area = area;
    }
  }
  if (best == nullptr) {
    return false;
  }

  cv::RotatedRect rect = cv::minAreaRect(*best);
  rect.center.x += static_cast<float>(x0);
  rect.center.y += static_cast<float>(y0);
  // Align gripper opening along major axis; cv::minAreaRect angle is in (-90, 0].
  float width = rect.size.width;
  float height = rect.size.height;
  float angle = rect.angle;
  if (width < height) {
    std::swap(width, height);
    angle += 90.0F;
  }
  angle = NormalizeGraspAngleDeg(angle);
  out.center = rect.center;
  out.size = cv::Size2f(width, height);
  out.angle_deg = angle;
  out.rect = rect;
  return true;
}

// Computes background-color-distance foreground mask using the outer border pixels in Lab space.
// Robust against shadows and uneven illumination where intensity-only Otsu merges object and desk.
inline bool BuildLabBorderForegroundMask(const cv::Mat & bgr, cv::Mat & mask_out)
{
  if (bgr.empty() || bgr.type() != CV_8UC3 || bgr.cols < 12 || bgr.rows < 12) {
    return false;
  }
  thread_local cv::Mat lab;
  thread_local cv::Mat diff;
  cv::cvtColor(bgr, lab, cv::COLOR_BGR2Lab);

  const int bw = std::clamp(std::min(bgr.cols, bgr.rows) / 16, 2, 3);
  std::vector<int> ls, as, bs;
  ls.reserve(static_cast<size_t>(2 * bw * (bgr.cols + bgr.rows)));
  as.reserve(ls.capacity());
  bs.reserve(ls.capacity());
  for (int y = 0; y < bgr.rows; ++y) {
    const bool in_tb = (y < bw || y >= bgr.rows - bw);
    const cv::Vec3b * row = lab.ptr<cv::Vec3b>(y);
    for (int x = 0; x < bgr.cols; ++x) {
      if (in_tb || x < bw || x >= bgr.cols - bw) {
        ls.push_back(row[x][0]);
        as.push_back(row[x][1]);
        bs.push_back(row[x][2]);
      }
    }
  }
  if (ls.empty()) {
    return false;
  }
  const size_t mid = ls.size() / 2;
  std::nth_element(ls.begin(), ls.begin() + static_cast<ptrdiff_t>(mid), ls.end());
  std::nth_element(as.begin(), as.begin() + static_cast<ptrdiff_t>(mid), as.end());
  std::nth_element(bs.begin(), bs.begin() + static_cast<ptrdiff_t>(mid), bs.end());
  const int bg_l = ls[mid];
  const int bg_a = as[mid];
  const int bg_b = bs[mid];

  diff.create(bgr.rows, bgr.cols, CV_8UC1);
  // Down-weight L relative to chroma (a, b) to tolerate cast shadows on flat tables.
  for (int y = 0; y < bgr.rows; ++y) {
    const cv::Vec3b * row = lab.ptr<cv::Vec3b>(y);
    uint8_t * dst = diff.ptr<uint8_t>(y);
    for (int x = 0; x < bgr.cols; ++x) {
      const float dl = static_cast<float>(static_cast<int>(row[x][0]) - bg_l) * 0.7F;
      const float da = static_cast<float>(static_cast<int>(row[x][1]) - bg_a) * 1.2F;
      const float db = static_cast<float>(static_cast<int>(row[x][2]) - bg_b) * 1.2F;
      const float d = std::sqrt(dl * dl + da * da + db * db);
      dst[x] = static_cast<uint8_t>(std::clamp(std::lround(d * 2.0F), 0L, 255L));
    }
  }

  double max_val = 0.0;
  cv::minMaxLoc(diff, nullptr, &max_val);
  if (max_val < 24.0) {
    return false;  // Flat/uniform ROI without enough Lab separation
  }
  const double otsu_t = cv::threshold(diff, mask_out, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
  // Reject degenerate threshold when background noise splits at near-zero deltaE.
  if (otsu_t < 18.0) {
    cv::threshold(diff, mask_out, 24.0, 255, cv::THRESH_BINARY);
  }
  static const cv::Mat kCloseKernel =
    cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
  static const cv::Mat kOpenKernel =
    cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
  cv::morphologyEx(mask_out, mask_out, cv::MORPH_CLOSE, kCloseKernel);
  cv::morphologyEx(mask_out, mask_out, cv::MORPH_OPEN, kOpenKernel);
  return true;
}

inline bool ComputeGrasp(const cv::Mat & image_bgr, const YoloBox & box, GraspTarget & out)
{
  if (image_bgr.empty() || image_bgr.type() != CV_8UC3 ||
      !std::isfinite(box.x0) || !std::isfinite(box.y0) ||
      !std::isfinite(box.x1) || !std::isfinite(box.y1)) {
    return false;
  }
  const int x0 = std::clamp(static_cast<int>(box.x0), 0, image_bgr.cols);
  const int y0 = std::clamp(static_cast<int>(box.y0), 0, image_bgr.rows);
  const int x1 = std::clamp(static_cast<int>(box.x1), 0, image_bgr.cols);
  const int y1 = std::clamp(static_cast<int>(box.y1), 0, image_bgr.rows);
  if (x1 - x0 < 12 || y1 - y0 < 12) {
    return false;
  }
  const int roi_w = x1 - x0;
  const int roi_h = y1 - y0;
  const cv::Mat roi = image_bgr(cv::Rect(x0, y0, roi_w, roi_h));

  // Cap grasp-contour analysis ROI to 160px on its longest side while preserving orientation.
  constexpr int kMaxGraspRoiDim = 160;
  const int max_dim = std::max(roi_w, roi_h);
  const int min_dim = std::min(roi_w, roi_h);
  const float cand_scale = (max_dim > kMaxGraspRoiDim)
    ? (static_cast<float>(kMaxGraspRoiDim) / static_cast<float>(max_dim))
    : 1.0F;
  const bool do_downscale =
    cand_scale < 1.0F && (static_cast<float>(min_dim) * cand_scale >= 12.0F);
  thread_local cv::Mat work_bgr;
  thread_local cv::Mat gray;
  thread_local cv::Mat binary;
  thread_local cv::Mat edges;

  const cv::Mat * src = &roi;
  float inv_x = 1.0F;
  float inv_y = 1.0F;
  if (do_downscale) {
    const int sw = std::max(12, static_cast<int>(std::lround(roi_w * cand_scale)));
    const int sh = std::max(12, static_cast<int>(std::lround(roi_h * cand_scale)));
    cv::resize(roi, work_bgr, cv::Size(sw, sh), 0.0, 0.0, cv::INTER_AREA);
    src = &work_bgr;
    inv_x = static_cast<float>(roi_w) / static_cast<float>(sw);
    inv_y = static_cast<float>(roi_h) / static_cast<float>(sh);
  }

  const float work_area = static_cast<float>(src->rows * src->cols);
  auto rescale_out = [&](GraspTarget & t) {
    if (do_downscale) {
      const float inv_avg = 0.5F * (inv_x + inv_y);
      t.center.x = static_cast<float>(x0) + t.center.x * inv_x;
      t.center.y = static_cast<float>(y0) + t.center.y * inv_y;
      t.size.width *= inv_avg;
      t.size.height *= inv_avg;
      t.rect.center = t.center;
      t.rect.size.width *= inv_avg;
      t.rect.size.height *= inv_avg;
    } else {
      t.center.x += static_cast<float>(x0);
      t.center.y += static_cast<float>(y0);
      t.rect.center = t.center;
    }
  };

  // Stage 0: Lab border-background color-distance foreground extraction
  if (BuildLabBorderForegroundMask(*src, binary) &&
      ExtractBestGraspFromMask(binary, 0, 0, work_area, out)) {
    rescale_out(out);
    return true;
  }

  cv::cvtColor(*src, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, gray, cv::Size(3, 3), 0);

  // Stage 1: Otsu thresholding fallback
  cv::threshold(gray, binary, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
  if (ExtractBestGraspFromMask(binary, 0, 0, work_area, out)) {
    rescale_out(out);
    return true;
  }

  // Stage 2: Canny + dilation fallback for low-contrast targets
  static const cv::Mat kDilateKernel =
    cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
  cv::Canny(gray, edges, 40.0, 120.0);
  cv::dilate(edges, edges, kDilateKernel);
  if (ExtractBestGraspFromMask(edges, 0, 0, work_area, out)) {
    rescale_out(out);
    return true;
  }
  return false;
}

// Smooths 180-degree symmetric grasp orientation in doubled-angle (cos 2theta, sin 2theta) space
// to prevent +89 <-> -89 degree wrap flips, alongside position and size EMA smoothing.
class GraspPoseSmoother
{
public:
  explicit GraspPoseSmoother(float alpha = 0.35F, float reset_dist_px = 40.0F) noexcept
  : alpha_(std::isfinite(alpha) ? std::clamp(alpha, 0.05F, 1.0F) : 0.35F),
    reset_dist_sq_((std::isfinite(reset_dist_px) && reset_dist_px > 0.0F)
      ? reset_dist_px * reset_dist_px : 1600.0F)
  {}

  void Reset() noexcept
  {
    initialized_ = false;
  }

  GraspTarget Update(const GraspTarget & meas) noexcept
  {
    if (!std::isfinite(meas.center.x) || !std::isfinite(meas.center.y) ||
        !std::isfinite(meas.size.width) || !std::isfinite(meas.size.height) ||
        !std::isfinite(meas.angle_deg)) {
      return meas;
    }
    constexpr float kDegToRad = 3.14159265358979323846F / 180.0F;
    constexpr float kRadToDeg = 180.0F / 3.14159265358979323846F;
    const float two_rad = 2.0F * NormalizeGraspAngleDeg(meas.angle_deg) * kDegToRad;
    const float c2 = std::cos(two_rad);
    const float s2 = std::sin(two_rad);

    if (!initialized_) {
      initialized_ = true;
      cx_ = meas.center.x;
      cy_ = meas.center.y;
      w_ = meas.size.width;
      h_ = meas.size.height;
      cos2_ = c2;
      sin2_ = s2;
      return meas;
    }

    const float dx = meas.center.x - cx_;
    const float dy = meas.center.y - cy_;
    if (dx * dx + dy * dy > reset_dist_sq_) {
      cx_ = meas.center.x;
      cy_ = meas.center.y;
      w_ = meas.size.width;
      h_ = meas.size.height;
      cos2_ = c2;
      sin2_ = s2;
      return meas;
    }

    const float a = alpha_;
    const float oma = 1.0F - a;
    cx_ = a * meas.center.x + oma * cx_;
    cy_ = a * meas.center.y + oma * cy_;
    w_ = a * meas.size.width + oma * w_;
    h_ = a * meas.size.height + oma * h_;
    cos2_ = a * c2 + oma * cos2_;
    sin2_ = a * s2 + oma * sin2_;

    const float norm = std::hypot(cos2_, sin2_);
    float smooth_deg = meas.angle_deg;
    if (norm > 1e-4F) {
      cos2_ /= norm;
      sin2_ /= norm;
      smooth_deg = NormalizeGraspAngleDeg(0.5F * std::atan2(sin2_, cos2_) * kRadToDeg);
    }

    GraspTarget out = meas;
    out.center = cv::Point2f(cx_, cy_);
    out.size = cv::Size2f(w_, h_);
    out.angle_deg = smooth_deg;
    out.rect.center = out.center;
    out.rect.size = out.size;
    out.rect.angle = smooth_deg;
    return out;
  }

private:
  float alpha_;
  float reset_dist_sq_;
  bool initialized_ = false;
  float cx_ = 0.0F;
  float cy_ = 0.0F;
  float w_ = 0.0F;
  float h_ = 0.0F;
  float cos2_ = 1.0F;
  float sin2_ = 0.0F;
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__GRASP_ESTIMATOR_HPP_
