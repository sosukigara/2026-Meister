// SPDX-License-Identifier: MIT
// Grasp contour/orientation estimation with Lab border-background foreground separation
// (with Otsu and Canny fallbacks) and solid-material moment centroid weighting.
#ifndef MEISTER_VISION__GRASP_ESTIMATOR_HPP_
#define MEISTER_VISION__GRASP_ESTIMATOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_vision/grasp_pose_smoother.hpp"
#include "umeonigiri_vision/rknn_yolo.hpp"

namespace umeonigiri_vision
{

// Min/max contour area ratio within ROI to reject noise and full-frame background.
constexpr float kMinGraspContourRatio = 0.12F;
constexpr float kMaxGraspContourRatio = 0.95F;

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
  // Align gripper opening along major axis; cv::minAreaRect angle is in (-90, 0].
  float width = rect.size.width;
  float height = rect.size.height;
  float angle = rect.angle;
  if (width < height) {
    std::swap(width, height);
    angle += 90.0F;
  }
  angle = NormalizeGraspAngleDeg(angle);

  // Blend contour moment centroid with minAreaRect center so asymmetric/L-shaped objects
  // pull the grasp point toward solid material rather than empty bounding-box space.
  cv::Point2f center_local = rect.center;
  const cv::Moments m = cv::moments(*best);
  if (std::isfinite(m.m00) && m.m00 > 1e-3) {
    const cv::Point2f moment_c(
      static_cast<float>(m.m10 / m.m00), static_cast<float>(m.m01 / m.m00));
    const cv::Rect bbox = rect.boundingRect();
    if (std::isfinite(moment_c.x) && std::isfinite(moment_c.y) &&
        moment_c.x >= bbox.x && moment_c.x <= bbox.x + bbox.width &&
        moment_c.y >= bbox.y && moment_c.y <= bbox.y + bbox.height) {
      center_local.x = 0.7F * moment_c.x + 0.3F * rect.center.x;
      center_local.y = 0.7F * moment_c.y + 0.3F * rect.center.y;
    }
  }
  center_local.x += static_cast<float>(x0);
  center_local.y += static_cast<float>(y0);

  out.center = center_local;
  out.size = cv::Size2f(width, height);
  out.angle_deg = angle;
  // Reconstruct rotated rect from canonical (major=width, minor=height, angle) so drawn
  // rectangle matches out.size/out.angle_deg even when width/height were swapped.
  out.rect = cv::RotatedRect(out.center, out.size, out.angle_deg);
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
  // Weighted Manhattan distance avoids per-pixel sqrt() (~4x faster on A76).
  for (int y = 0; y < bgr.rows; ++y) {
    const cv::Vec3b * row = lab.ptr<cv::Vec3b>(y);
    uint8_t * dst = diff.ptr<uint8_t>(y);
    for (int x = 0; x < bgr.cols; ++x) {
      const float dl = static_cast<float>(std::abs(static_cast<int>(row[x][0]) - bg_l)) * 0.6F;
      const float da = static_cast<float>(std::abs(static_cast<int>(row[x][1]) - bg_a));
      const float db = static_cast<float>(std::abs(static_cast<int>(row[x][2]) - bg_b));
      const float d = dl + da + db;
      dst[x] = static_cast<uint8_t>(std::clamp(static_cast<int>(d * 1.5F), 0, 255));
    }
  }

  double max_val = 0.0;
  cv::minMaxLoc(diff, nullptr, &max_val);
  if (max_val < 24.0) {
    return false;
  }
  const double otsu_t = cv::threshold(diff, mask_out, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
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

  // Cap grasp ROI to 96px on longest side (2.8x fewer pixels than 160px) to eliminate tail spikes
  // while keeping sub-degree orientation accuracy on compact desk objects.
  constexpr int kMaxGraspRoiDim = 96;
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
      t.rect = cv::RotatedRect(t.center, t.size, t.angle_deg);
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

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__GRASP_ESTIMATOR_HPP_
