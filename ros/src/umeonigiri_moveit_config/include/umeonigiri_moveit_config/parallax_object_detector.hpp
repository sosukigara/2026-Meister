#ifndef UMEONIGIRI_MOVEIT_CONFIG__PARALLAX_OBJECT_DETECTOR_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__PARALLAX_OBJECT_DETECTOR_HPP_

// Class-agnostic 3D object verification & grasp-geometry extraction for a single
// eye-in-hand RGB camera without custom model training:
//   1. Analytical ground-plane homography warping eliminates flat floor texture & cast shadows.
//   2. Two-view ray-ray triangulation recovers metric height Z above floor.
//   3. Local Lab-color + edge ROI segmentation + cv::minAreaRect extracts grasp width & yaw.
//   4. /map OccupancyGrid wall proximity filter rejects walls and fixed structures.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "umeonigiri_moveit_config/eye_in_hand_kinematics.hpp"
#include "umeonigiri_moveit_config/map_safety.hpp"

namespace umeonigiri_grasp
{

struct ParallaxEvidence
{
  cv::Mat mask;         // CV_8UC1 binary parallax hotspot mask (255 = elevated above floor)
  cv::Mat valid_region; // CV_8UC1 valid overlap mask after homography warp
  double baseline_m = 0.0;
  double scale_x = 1.0; // Mask-to-source width scale (<= 1.0 when downsampled)
  double scale_y = 1.0; // Mask-to-source height scale (<= 1.0 when downsampled)
  bool active = false;
};

struct TriangulatedPoint
{
  Vec3 xyz{};
  double height_above_floor_m = 0.0;
  double ray_gap_m = 0.0;
};

struct GraspGeometry
{
  double cx = 0.0;
  double cy = 0.0;
  double short_width_m = 0.0;
  double long_length_m = 0.0;
  double aspect_ratio = 1.0;
  double grasp_yaw_rad = 0.0;  // Optimal gripper-opening direction angle in image/optical XY
  bool valid = false;
  bool graspable = true;
};

inline Mat3 mat3_transpose(const Mat3 & m) noexcept
{
  return Mat3{{
    {m[0][0], m[1][0], m[2][0]},
    {m[0][1], m[1][1], m[2][1]},
    {m[0][2], m[1][2], m[2][2]},
  }};
}

// Computes exact 3x3 pixel homography H mapping floor-plane points (z = plane_z)
// from previous camera frame to current camera frame: p_curr ~ H * p_prev.
// Both camera poses must be expressed in the same fixed world/odom/base frame.
inline std::optional<cv::Mat> compute_ground_plane_homography(
  const Vec3 & cam_prev,
  const Mat3 & r_world_opt_prev,
  const Vec3 & cam_curr,
  const Mat3 & r_world_opt_curr,
  double plane_z,
  const CameraIntrinsics & intr) noexcept
{
  if (!std::isfinite(cam_prev[0]) || !std::isfinite(cam_prev[1]) || !std::isfinite(cam_prev[2]) ||
    !std::isfinite(cam_curr[0]) || !std::isfinite(cam_curr[1]) || !std::isfinite(cam_curr[2]) ||
    !std::isfinite(plane_z))
  {
    return std::nullopt;
  }
  const double d = cam_prev[2] - plane_z;
  if (!std::isfinite(d) || d <= 0.05 || (cam_curr[2] - plane_z) <= 0.05) {
    return std::nullopt;
  }

  // Relative transform mapping a point in prev optical frame into curr optical frame:
  //   X_curr = R_rel * X_prev + t_rel
  const Mat3 r_curr_t = mat3_transpose(r_world_opt_curr);
  const Mat3 r_rel = mat3_mul(r_curr_t, r_world_opt_prev);
  const Vec3 dc{
    cam_prev[0] - cam_curr[0],
    cam_prev[1] - cam_curr[1],
    cam_prev[2] - cam_curr[2],
  };
  const Vec3 t_rel = mat3_vec(r_curr_t, dc);

  // Floor plane in world frame: z = plane_z -> normal n_world = (0, 0, 1).
  // In prev optical frame: n_prev^T * X_prev = -d, where n_prev = R_prev^T * (0,0,1).
  // Therefore (1 / d) * (-n_prev^T * X_prev) = 1 -> H_norm = R_rel - (t_rel * n_prev^T) / d.
  const Vec3 n_prev{
    r_world_opt_prev[2][0],
    r_world_opt_prev[2][1],
    r_world_opt_prev[2][2],
  };

  cv::Mat h_norm(3, 3, CV_64F);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      h_norm.at<double>(i, j) = r_rel[i][j] - (t_rel[i] * n_prev[j]) / d;
    }
  }

  const double fx = intr.fx();
  const double fy = intr.fy();
  const double cx = intr.cx();
  const double cy = intr.cy();
  if (!std::isfinite(fx) || fx <= 0.0 || !std::isfinite(fy) || fy <= 0.0 ||
    !std::isfinite(cx) || !std::isfinite(cy))
  {
    return std::nullopt;
  }
  cv::Mat k_mat = (cv::Mat_<double>(3, 3) <<
    fx, 0.0, cx,
    0.0, fy, cy,
    0.0, 0.0, 1.0);
  cv::Mat k_inv = (cv::Mat_<double>(3, 3) <<
    1.0 / fx, 0.0, -cx / fx,
    0.0, 1.0 / fy, -cy / fy,
    0.0, 0.0, 1.0);

  cv::Mat h_pix = k_mat * h_norm * k_inv;
  const double scale = h_pix.at<double>(2, 2);
  if (!std::isfinite(scale) || std::abs(scale) < 1e-9) {
    return std::nullopt;
  }
  h_pix /= scale;
  if (!cv::checkRange(h_pix)) {
    return std::nullopt;
  }
  return h_pix;
}

// Warps prev_bgr onto curr_bgr via the floor homography and extracts regions where
// elevated 3D objects produce parallax residuals (flat floor texture & shadows cancel out).
inline ParallaxEvidence compute_parallax_evidence(
  const cv::Mat & prev_bgr,
  const cv::Mat & curr_bgr,
  const cv::Mat & h_prev_to_curr,
  double baseline_m,
  double bottom_exclude_ratio = 0.0,
  double diff_thresh = 24.0)
{
  ParallaxEvidence out;
  out.baseline_m = std::isfinite(baseline_m) ? baseline_m : 0.0;
  if (prev_bgr.empty() || curr_bgr.empty() || prev_bgr.size() != curr_bgr.size() ||
    prev_bgr.type() != CV_8UC3 || curr_bgr.type() != CV_8UC3 ||
    h_prev_to_curr.rows != 3 || h_prev_to_curr.cols != 3 ||
    (h_prev_to_curr.type() != CV_64F && h_prev_to_curr.type() != CV_32F))
  {
    return out;
  }
  bottom_exclude_ratio = std::isfinite(bottom_exclude_ratio) ? bottom_exclude_ratio : 0.0;
  diff_thresh = (std::isfinite(diff_thresh) && diff_thresh > 0.0) ? diff_thresh : 24.0;

  cv::Mat h_64f;
  if (h_prev_to_curr.type() == CV_64F) {
    h_64f = h_prev_to_curr;
  } else {
    h_prev_to_curr.convertTo(h_64f, CV_64F);
  }

  // Run homography warp + Lab residual at <=160px width (~16x fewer pixels vs 640px).
  constexpr int kMaxParallaxWidth = 160;
  cv::Mat prev_work = prev_bgr;
  cv::Mat curr_work = curr_bgr;
  cv::Mat h_work = h_64f;
  double sx = 1.0;
  double sy = 1.0;
  if (curr_bgr.cols > kMaxParallaxWidth) {
    const int sw = kMaxParallaxWidth;
    const int sh = std::max(
        1, static_cast<int>(std::lround(
            static_cast<double>(curr_bgr.rows) * (static_cast<double>(sw) / curr_bgr.cols))));
    sx = static_cast<double>(sw) / static_cast<double>(curr_bgr.cols);
    sy = static_cast<double>(sh) / static_cast<double>(curr_bgr.rows);
    cv::resize(prev_bgr, prev_work, cv::Size(sw, sh), 0.0, 0.0, cv::INTER_AREA);
    cv::resize(curr_bgr, curr_work, cv::Size(sw, sh), 0.0, 0.0, cv::INTER_AREA);
    const cv::Mat s_mat = (cv::Mat_<double>(3, 3) <<
      sx, 0.0, 0.0,
      0.0, sy, 0.0,
      0.0, 0.0, 1.0);
    const cv::Mat s_inv = (cv::Mat_<double>(3, 3) <<
      1.0 / sx, 0.0, 0.0,
      0.0, 1.0 / sy, 0.0,
      0.0, 0.0, 1.0);
    h_work = s_mat * h_64f * s_inv;
  }

  cv::Mat warped;
  cv::warpPerspective(
      prev_work, warped, h_work, curr_work.size(),
      cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));

  // Track which pixels came from inside prev_work (eroded to suppress border interpolation artifacts).
  cv::Mat ones(prev_work.size(), CV_8UC1, cv::Scalar(255));
  cv::Mat valid;
  cv::warpPerspective(
      ones, valid, h_work, curr_work.size(),
      cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
  static const cv::Mat kErodeSmall = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
  static const cv::Mat kErodeLarge = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));
  cv::erode(valid, valid, (sx < 0.75) ? kErodeSmall : kErodeLarge);

  if (bottom_exclude_ratio > 0.0) {
    const int valid_h = std::max(
        1,
        static_cast<int>(std::floor(
            static_cast<double>(curr_work.rows) * (1.0 - std::clamp(bottom_exclude_ratio, 0.0,
        0.45)))));
    if (valid_h < valid.rows) {
      valid.rowRange(valid_h, valid.rows).setTo(0);
    }
  }

  // Blur slightly before Lab residual so sub-pixel odometry jitter on floor grain cancels out.
  const int blur_sz = (sx < 0.75) ? 3 : 5;
  cv::Mat curr_blur, warp_blur, curr_lab, warp_lab;
  cv::GaussianBlur(curr_work, curr_blur, cv::Size(blur_sz, blur_sz), 0.0);
  cv::GaussianBlur(warped, warp_blur, cv::Size(blur_sz, blur_sz), 0.0);
  cv::cvtColor(curr_blur, curr_lab, cv::COLOR_BGR2Lab);
  cv::cvtColor(warp_blur, warp_lab, cv::COLOR_BGR2Lab);

  // Compensate global exposure/luminance shift across valid pixels before Lab residual.
  int64_t l_diff_sum = 0;
  int64_t valid_count = 0;
  for (int y = 0; y < curr_lab.rows; ++y) {
    const cv::Vec3b * cp = curr_lab.ptr<cv::Vec3b>(y);
    const cv::Vec3b * wp = warp_lab.ptr<cv::Vec3b>(y);
    const uint8_t * vp = valid.ptr<uint8_t>(y);
    for (int x = 0; x < curr_lab.cols; ++x) {
      if (vp[x] != 0) {
        l_diff_sum += static_cast<int>(cp[x][0]) - static_cast<int>(wp[x][0]);
        ++valid_count;
      }
    }
  }
  const int mean_dl = (valid_count > 0) ? static_cast<int>(l_diff_sum / valid_count) : 0;

  // Single-pass integer weighted Lab residual avoids 6 temporary cv::Mat allocations per frame.
  cv::Mat mask(curr_lab.rows, curr_lab.cols, CV_8UC1);
  const int thresh_q = static_cast<int>(std::lround(diff_thresh * 20.0));
  int64_t changed_count = 0;
  for (int y = 0; y < curr_lab.rows; ++y) {
    const cv::Vec3b * cp = curr_lab.ptr<cv::Vec3b>(y);
    const cv::Vec3b * wp = warp_lab.ptr<cv::Vec3b>(y);
    const uint8_t * vp = valid.ptr<uint8_t>(y);
    uint8_t * mp = mask.ptr<uint8_t>(y);
    for (int x = 0; x < curr_lab.cols; ++x) {
      if (vp[x] == 0) {
        mp[x] = 0;
        continue;
      }
      const int dl = std::abs(static_cast<int>(cp[x][0]) - static_cast<int>(wp[x][0]) - mean_dl);
      const int da = std::abs(static_cast<int>(cp[x][1]) - static_cast<int>(wp[x][1]));
      const int db = std::abs(static_cast<int>(cp[x][2]) - static_cast<int>(wp[x][2]));
      // 13/20 = 0.65, 27/20 = 1.35 (exact fixed-point equivalent).
      const bool changed = ((13 * dl + 27 * (da + db)) > thresh_q);
      mp[x] = changed ? 255 : 0;
      if (changed) {
        ++changed_count;
      }
    }
  }
  // Reject frame if >50% of valid floor pixels changed (global lighting / severe homography error).
  if (valid_count == 0 || (changed_count * 2) > valid_count) {
    return out;
  }

  static const cv::Mat kOpen = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
  static const cv::Mat kCloseSmall = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
  static const cv::Mat kCloseLarge = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(9, 9));
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kOpen);
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, (sx < 0.75) ? kCloseSmall : kCloseLarge);

  out.mask = std::move(mask);
  out.valid_region = std::move(valid);
  out.scale_x = sx;
  out.scale_y = sy;
  out.active = true;
  return out;
}

// Fraction of a bounding box that overlaps the parallax hotspot mask (within valid region).
inline double parallax_box_overlap_ratio(
  const ParallaxEvidence & ev, double cx, double cy, double w, double h) noexcept
{
  if (!ev.active || ev.mask.empty() || ev.valid_region.empty() ||
    ev.mask.type() != CV_8UC1 || ev.valid_region.type() != CV_8UC1 ||
    ev.mask.size() != ev.valid_region.size() ||
    !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) || !std::isfinite(h) ||
    w < 0.0 || h < 0.0)
  {
    return -1.0;
  }
  const double sx = (std::isfinite(ev.scale_x) && ev.scale_x > 0.0) ? ev.scale_x : 1.0;
  const double sy = (std::isfinite(ev.scale_y) && ev.scale_y > 0.0) ? ev.scale_y : 1.0;
  const double scx = cx * sx;
  const double scy = cy * sy;
  const double sw = w * sx;
  const double sh = h * sy;
  const int x0 = std::clamp(static_cast<int>(std::floor(scx - 0.5 * sw)), 0, ev.mask.cols - 1);
  const int y0 = std::clamp(static_cast<int>(std::floor(scy - 0.5 * sh)), 0, ev.mask.rows - 1);
  const int x1 = std::clamp(static_cast<int>(std::ceil(scx + 0.5 * sw)), x0 + 1, ev.mask.cols);
  const int y1 = std::clamp(static_cast<int>(std::ceil(scy + 0.5 * sh)), y0 + 1, ev.mask.rows);
  const cv::Rect r(x0, y0, x1 - x0, y1 - y0);
  const int valid_px = cv::countNonZero(ev.valid_region(r));
  const int min_valid_px = std::max(4, static_cast<int>(std::lround(16.0 * sx * sy)));
  if (valid_px < min_valid_px) {
    return -1.0;  // Outside warped overlap; do not penalize.
  }
  const int hit_px = cv::countNonZero(ev.mask(r));
  return static_cast<double>(hit_px) / static_cast<double>(valid_px);
}

// Exact two-view midpoint ray-ray triangulation from two known eye-in-hand camera poses.
inline std::optional<TriangulatedPoint> triangulate_two_view_3d(
  double u1,
  double v1,
  const Vec3 & cam1,
  const Mat3 & r_opt1,
  double u2,
  double v2,
  const Vec3 & cam2,
  const Mat3 & r_opt2,
  double floor_z,
  const CameraIntrinsics & intr,
  double max_ray_gap_m = 0.035) noexcept
{
  if (!std::isfinite(u1) || !std::isfinite(v1) || !std::isfinite(u2) || !std::isfinite(v2) ||
    !std::isfinite(cam1[0]) || !std::isfinite(cam1[1]) || !std::isfinite(cam1[2]) ||
    !std::isfinite(cam2[0]) || !std::isfinite(cam2[1]) || !std::isfinite(cam2[2]) ||
    !std::isfinite(floor_z) || !std::isfinite(max_ray_gap_m) || max_ray_gap_m < 0.0)
  {
    return std::nullopt;
  }
  const double fx = intr.fx();
  const double fy = intr.fy();
  if (!std::isfinite(fx) || fx <= 0.0 || !std::isfinite(fy) || fy <= 0.0 ||
    !std::isfinite(intr.cx()) || !std::isfinite(intr.cy()))
  {
    return std::nullopt;
  }
  const double inv_fx = 1.0 / fx;
  const double inv_fy = 1.0 / fy;
  auto make_unit_ray = [&](double u, double v, const Mat3 & r_opt) -> Vec3 {
      const Vec3 ro{(u - intr.cx()) * inv_fx, (v - intr.cy()) * inv_fy, 1.0};
      const Vec3 rw = mat3_vec(r_opt, ro);
      const double n = std::sqrt(rw[0] * rw[0] + rw[1] * rw[1] + rw[2] * rw[2]);
      return (n > 1e-9) ? Vec3{rw[0] / n, rw[1] / n, rw[2] / n} : Vec3{0.0, 0.0, -1.0};
    };

  const Vec3 d1 = make_unit_ray(u1, v1, r_opt1);
  const Vec3 d2 = make_unit_ray(u2, v2, r_opt2);
  const Vec3 w0{cam1[0] - cam2[0], cam1[1] - cam2[1], cam1[2] - cam2[2]};

  const double b = d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2];
  const double d = d1[0] * w0[0] + d1[1] * w0[1] + d1[2] * w0[2];
  const double e = d2[0] * w0[0] + d2[1] * w0[1] + d2[2] * w0[2];
  const double denom = 1.0 - b * b;
  if (!std::isfinite(denom) || denom < 1e-5) {
    return std::nullopt;  // Nearly parallel rays
  }

  const double t1 = (b * e - d) / denom;
  const double t2 = (e - b * d) / denom;
  if (!std::isfinite(t1) || !std::isfinite(t2) || t1 <= 0.03 || t2 <= 0.03 || t1 > 3.5 ||
    t2 > 3.5)
  {
    return std::nullopt;
  }

  const Vec3 p1{cam1[0] + t1 * d1[0], cam1[1] + t1 * d1[1], cam1[2] + t1 * d1[2]};
  const Vec3 p2{cam2[0] + t2 * d2[0], cam2[1] + t2 * d2[1], cam2[2] + t2 * d2[2]};
  const double gap = std::sqrt(
    (p1[0] - p2[0]) * (p1[0] - p2[0]) +
    (p1[1] - p2[1]) * (p1[1] - p2[1]) +
    (p1[2] - p2[2]) * (p1[2] - p2[2]));
  if (!std::isfinite(gap) || gap > max_ray_gap_m) {
    return std::nullopt;
  }

  const Vec3 mid{0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]), 0.5 * (p1[2] + p2[2])};
  return TriangulatedPoint{mid, mid[2] - floor_z, gap};
}

// Class-agnostic local ROI segmentation (Lab color distance from ROI border + Otsu + morphology)
// + cv::minAreaRect -> extracts metric short-side width, long-side length, and optimal grasp yaw.
inline GraspGeometry extract_class_agnostic_grasp_geometry(
  const cv::Mat & bgr,
  double box_cx,
  double box_cy,
  double box_w,
  double box_h,
  const Vec3 & cam_pos,
  const Mat3 & r_base_opt,
  double plane_z,
  const CameraIntrinsics & intr,
  double max_grasp_width_m = 0.075)
{
  GraspGeometry out;
  out.cx = std::isfinite(box_cx) ? box_cx : 0.0;
  out.cy = std::isfinite(box_cy) ? box_cy : 0.0;
  if (bgr.empty() || bgr.type() != CV_8UC3 ||
    !std::isfinite(box_cx) || !std::isfinite(box_cy) ||
    !std::isfinite(box_w) || !std::isfinite(box_h) ||
    !std::isfinite(plane_z) || !std::isfinite(max_grasp_width_m) ||
    box_w < 8.0 || box_h < 8.0)
  {
    return out;
  }

  const int pad = 6;
  const int x0 = std::clamp(static_cast<int>(std::floor(box_cx - 0.5 * box_w)) - pad, 0,
      bgr.cols - 1);
  const int y0 = std::clamp(static_cast<int>(std::floor(box_cy - 0.5 * box_h)) - pad, 0,
      bgr.rows - 1);
  const int x1 = std::clamp(static_cast<int>(std::ceil(box_cx + 0.5 * box_w)) + pad, x0 + 1,
      bgr.cols);
  const int y1 = std::clamp(static_cast<int>(std::ceil(box_cy + 0.5 * box_h)) + pad, y0 + 1,
      bgr.rows);
  const int rw = x1 - x0;
  const int rh = y1 - y0;
  if (rw < 10 || rh < 10) {
    return out;
  }

  cv::Mat roi_lab;
  cv::cvtColor(bgr(cv::Rect(x0, y0, rw, rh)), roi_lab, cv::COLOR_BGR2Lab);
  cv::GaussianBlur(roi_lab, roi_lab, cv::Size(3, 3), 0.0);

  // Zero-heap 256-bin histogram median of the 1-px ROI border resists shadows and adjacent objects.
  std::array<std::array<int, 256>, 3> bhist{};
  int bcount = 0;
  auto accum_px = [&](const cv::Vec3b & p) {
      ++bhist[0][p[0]];
      ++bhist[1][p[1]];
      ++bhist[2][p[2]];
      ++bcount;
    };
  const cv::Vec3b * top_row = roi_lab.ptr<cv::Vec3b>(0);
  for (int x = 0; x < rw; ++x) {
    accum_px(top_row[x]);
  }
  if (rh > 1) {
    const cv::Vec3b * bot_row = roi_lab.ptr<cv::Vec3b>(rh - 1);
    for (int x = 0; x < rw; ++x) {
      accum_px(bot_row[x]);
    }
  }
  for (int y = 1; y + 1 < rh; ++y) {
    const cv::Vec3b * rp = roi_lab.ptr<cv::Vec3b>(y);
    accum_px(rp[0]);
    if (rw > 1) {accum_px(rp[rw - 1]);}
  }
  auto hist_median = [&](int ch) -> double {
      if (bcount == 0) {return 128.0;}
      const int half = bcount / 2;
      int acc = 0;
      for (int v = 0; v < 256; ++v) {
        acc += bhist[static_cast<size_t>(ch)][static_cast<size_t>(v)];
        if (acc > half) {return static_cast<double>(v);}
      }
      return 128.0;
    };
  const double bg_l = hist_median(0);
  const double bg_a = hist_median(1);
  const double bg_b = hist_median(2);

  cv::Mat dist_u8(rh, rw, CV_8UC1);
  for (int y = 0; y < rh; ++y) {
    const cv::Vec3b * sp = roi_lab.ptr<cv::Vec3b>(y);
    uint8_t * dp = dist_u8.ptr<uint8_t>(y);
    for (int x = 0; x < rw; ++x) {
      const double dl = static_cast<double>(sp[x][0]) - bg_l;
      const double da = static_cast<double>(sp[x][1]) - bg_a;
      const double db = static_cast<double>(sp[x][2]) - bg_b;
      // Downweight darker-only luminance shifts to avoid merging cast shadows into object mask.
      const double l_term = (dl < 0.0) ? (0.45 * dl) : (0.85 * dl);
      const double d = std::sqrt(l_term * l_term + 1.5 * da * da + 1.5 * db * db);
      dp[x] = static_cast<uint8_t>(std::clamp(std::lround(d), 0L, 255L));
    }
  }

  cv::Mat mask;
  cv::threshold(dist_u8, mask, 0.0, 255.0, cv::THRESH_BINARY | cv::THRESH_OTSU);
  static const cv::Mat kOpen = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
  static const cv::Mat kClose = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kOpen);
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kClose);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  const double roi_area = static_cast<double>(rw * rh);
  const std::vector<cv::Point> * best = nullptr;
  double best_area = 0.0;
  for (const auto & c : contours) {
    const double a = cv::contourArea(c);
    if (a < 0.05 * roi_area || a > 0.92 * roi_area) {
      continue;
    }
    if (a > best_area) {
      best_area = a;
      best = &c;
    }
  }
  if (best == nullptr) {
    return out;
  }

  const cv::Moments m = cv::moments(*best);
  if (m.m00 > 1e-6) {
    out.cx = static_cast<double>(x0) + m.m10 / m.m00;
    out.cy = static_cast<double>(y0) + m.m01 / m.m00;
  }

  const cv::RotatedRect rr = cv::minAreaRect(*best);
  cv::Point2f pts[4];
  rr.points(pts);
  // Compute both edges of the rotated box in metric base XY by projecting corners onto plane_z.
  auto proj_pt = [&](const cv::Point2f & p) -> std::optional<Vec3> {
      return pixel_to_base_3d(
          static_cast<double>(x0) + p.x,
          static_cast<double>(y0) + p.y,
          plane_z, cam_pos, r_base_opt, intr, 0.03, 2.5);
    };
  auto p0 = proj_pt(pts[0]);
  auto p1 = proj_pt(pts[1]);
  auto p2 = proj_pt(pts[2]);
  if (!p0.has_value() || !p1.has_value() || !p2.has_value()) {
    return out;
  }

  const double e01_x = (*p1)[0] - (*p0)[0];
  const double e01_y = (*p1)[1] - (*p0)[1];
  const double e12_x = (*p2)[0] - (*p1)[0];
  const double e12_y = (*p2)[1] - (*p1)[1];
  const double len01 = std::hypot(e01_x, e01_y);
  const double len12 = std::hypot(e12_x, e12_y);

  // Grasp opening axis should align with the SHORT edge (perpendicular to the long edge).
  if (len01 <= len12) {
    out.short_width_m = len01;
    out.long_length_m = len12;
    out.grasp_yaw_rad = std::atan2(e01_y, e01_x);
  } else {
    out.short_width_m = len12;
    out.long_length_m = len01;
    out.grasp_yaw_rad = std::atan2(e12_y, e12_x);
  }
  // Wrap grasp_yaw_rad to [-pi/2, pi/2] since parallel jaws are 180-deg symmetric.
  while (out.grasp_yaw_rad > 0.5 * kPi) {out.grasp_yaw_rad -= kPi;}
  while (out.grasp_yaw_rad < -0.5 * kPi) {out.grasp_yaw_rad += kPi;}
  out.aspect_ratio = (out.short_width_m > 1e-4) ? (out.long_length_m / out.short_width_m) : 1.0;
  out.graspable = (out.short_width_m >= 0.008 && out.short_width_m <= max_grasp_width_m);
  out.valid = true;
  return out;
}

// Returns true if world/map point (map_x, map_y) is within wall_margin_m of an occupied /map cell.
inline bool is_point_near_map_wall(
  const OccupancyGrid2D & grid,
  double map_x,
  double map_y,
  double wall_margin_m = 0.12,
  int8_t occupied_threshold = 50) noexcept
{
  if (!grid.valid() || !std::isfinite(map_x) || !std::isfinite(map_y) ||
    !std::isfinite(wall_margin_m) || wall_margin_m < 0.0)
  {
    return false;
  }
  const double dx = map_x - grid.origin_x;
  const double dy = map_y - grid.origin_y;
  const double c = std::cos(grid.origin_yaw);
  const double s = std::sin(grid.origin_yaw);
  const double inv_res = 1.0 / grid.resolution;
  const double gx_f = (c * dx + s * dy) * inv_res;
  const double gy_f = (-s * dx + c * dy) * inv_res;
  const int r_cells = std::max(0, static_cast<int>(std::ceil(wall_margin_m * inv_res)));
  const int cx = static_cast<int>(std::floor(gx_f));
  const int cy = static_cast<int>(std::floor(gy_f));
  const double margin_sq = wall_margin_m * wall_margin_m;

  for (int gy = std::max(0, cy - r_cells); gy <= std::min(grid.height - 1, cy + r_cells); ++gy) {
    for (int gx = std::max(0, cx - r_cells); gx <= std::min(grid.width - 1, cx + r_cells); ++gx) {
      const int8_t val = grid.data[static_cast<size_t>(gy) * static_cast<size_t>(grid.width) +
          static_cast<size_t>(gx)];
      if (val >= occupied_threshold) {
        const double cell_dx = (static_cast<double>(gx) + 0.5 - gx_f) * grid.resolution;
        const double cell_dy = (static_cast<double>(gy) + 0.5 - gy_f) * grid.resolution;
        if (cell_dx * cell_dx + cell_dy * cell_dy <= margin_sq) {
          return true;
        }
      }
    }
  }
  return false;
}


// Online adaptive floor color model in Lab space (zero training required).
// Learns floor mean & variance from zero-parallax pixels so low-contrast trash on
// wood, tile, or carpet stands out via Mahalanobis distance.
class OnlineFloorModel {
public:
  void update(
    const cv::Mat & bgr,
    const ParallaxEvidence & parallax_ev,
    double bottom_exclude_ratio = 0.0,
    double alpha = 0.12)
  {
    if (bgr.empty() || bgr.type() != CV_8UC3) {return;}
    bottom_exclude_ratio = std::isfinite(bottom_exclude_ratio) ? bottom_exclude_ratio : 0.0;
    alpha = std::isfinite(alpha) ? alpha : 0.12;
    // Downscale to <=160px before BGR->Lab (~16x faster than 640x360) and use histogram median+MAD
    // so large objects or shadows in frame cannot bias the learned floor distribution.
    constexpr int kMaxFloorWidth = 160;
    cv::Mat small_bgr = bgr;
    if (bgr.cols > kMaxFloorWidth) {
      const int sh = std::max(
          1, static_cast<int>(std::lround(
              static_cast<double>(bgr.rows) * (static_cast<double>(kMaxFloorWidth) / bgr.cols))));
      cv::resize(bgr, small_bgr, cv::Size(kMaxFloorWidth, sh), 0.0, 0.0, cv::INTER_AREA);
    }
    cv::Mat lab;
    cv::cvtColor(small_bgr, lab, cv::COLOR_BGR2Lab);

    const int valid_h = (bottom_exclude_ratio > 0.0) ?
      std::max(1, static_cast<int>(std::floor(
          static_cast<double>(lab.rows) * (1.0 - std::clamp(bottom_exclude_ratio, 0.0, 0.45))))) :
      lab.rows;

    cv::Mat valid_small, mask_small;
    const bool use_parallax =
      parallax_ev.active &&
      !parallax_ev.valid_region.empty() && parallax_ev.valid_region.type() == CV_8UC1 &&
      !parallax_ev.mask.empty() && parallax_ev.mask.type() == CV_8UC1;
    if (use_parallax) {
      valid_small = parallax_ev.valid_region;
      mask_small = parallax_ev.mask;
      if (valid_small.size() != lab.size()) {
        cv::resize(valid_small, valid_small, lab.size(), 0.0, 0.0, cv::INTER_NEAREST);
      }
      if (mask_small.size() != lab.size()) {
        cv::resize(mask_small, mask_small, lab.size(), 0.0, 0.0, cv::INTER_NEAREST);
      }
    }

    std::array<std::array<int, 256>, 3> hist{};
    int total_px = 0;
    for (int y = 0; y < valid_h; ++y) {
      const cv::Vec3b * lp = lab.ptr<cv::Vec3b>(y);
      const uint8_t * vp = use_parallax ? valid_small.ptr<uint8_t>(y) : nullptr;
      const uint8_t * mp = use_parallax ? mask_small.ptr<uint8_t>(y) : nullptr;
      for (int x = 0; x < lab.cols; ++x) {
        if (use_parallax && (vp[x] == 0 || mp[x] != 0)) {
          continue;
        }
        ++hist[0][lp[x][0]];
        ++hist[1][lp[x][1]];
        ++hist[2][lp[x][2]];
        ++total_px;
      }
    }
    if (total_px < 40) {return;}

    std::array<double, 3> cur_mean{};
    std::array<double, 3> cur_var{};
    const std::array<double, 3> min_var{16.0, 9.0, 9.0};
    const int half = total_px / 2;
    for (int c = 0; c < 3; ++c) {
      int acc = 0;
      int med = 128;
      for (int v = 0; v < 256; ++v) {
        acc += hist[c][static_cast<size_t>(v)];
        if (acc > half) {
          med = v;
          break;
        }
      }
      // Compute MAD directly from the 256-bin histogram (O(256), robust to 49% outliers).
      int mad_acc = 0;
      int mad = 0;
      for (int d = 0; d < 256; ++d) {
        if (d == 0) {
          mad_acc += hist[c][static_cast<size_t>(med)];
        } else {
          if (med - d >= 0) {mad_acc += hist[c][static_cast<size_t>(med - d)];}
          if (med + d < 256) {mad_acc += hist[c][static_cast<size_t>(med + d)];}
        }
        if (mad_acc > half) {
          mad = d;
          break;
        }
      }
      const double sigma = 1.4826 * static_cast<double>(mad);
      cur_mean[c] = static_cast<double>(med);
      cur_var[c] = std::max(min_var[c], sigma * sigma);
    }

    if (!initialized_) {
      mean_ = cur_mean;
      var_ = cur_var;
      initialized_ = true;
    } else {
      const double a = std::clamp(alpha, 0.02, 0.5);
      for (int i = 0; i < 3; ++i) {
        mean_[i] = (1.0 - a) * mean_[i] + a * cur_mean[i];
        var_[i] = (1.0 - a) * var_[i] + a * cur_var[i];
      }
    }
    ++samples_;
  }

  bool ready() const noexcept {return initialized_ && samples_ >= 2;}

  // Returns Mahalanobis-like Lab deviation of ROI center from the learned floor model.
  double box_floor_deviation(
    const cv::Mat & bgr, double cx, double cy, double w, double h) const
  {
    if (!ready() || bgr.empty() || bgr.type() != CV_8UC3 ||
      !std::isfinite(cx) || !std::isfinite(cy) ||
      !std::isfinite(w) || !std::isfinite(h) || w < 0.0 || h < 0.0)
    {
      return 0.0;
    }
    const int x0 = std::clamp(static_cast<int>(std::floor(cx - 0.35 * w)), 0, bgr.cols - 1);
    const int y0 = std::clamp(static_cast<int>(std::floor(cy - 0.35 * h)), 0, bgr.rows - 1);
    const int x1 = std::clamp(static_cast<int>(std::ceil(cx + 0.35 * w)), x0 + 1, bgr.cols);
    const int y1 = std::clamp(static_cast<int>(std::ceil(cy + 0.35 * h)), y0 + 1, bgr.rows);
    cv::Mat roi_lab;
    cv::cvtColor(bgr(cv::Rect(x0, y0, x1 - x0, y1 - y0)), roi_lab, cv::COLOR_BGR2Lab);
    const cv::Scalar m = cv::mean(roi_lab);
    const double dl = m[0] - mean_[0];
    const double da = m[1] - mean_[1];
    const double db = m[2] - mean_[2];
    return std::sqrt((dl * dl) / var_[0] + 1.5 * (da * da) / var_[1] + 1.5 * (db * db) / var_[2]);
  }

private:
  bool initialized_ = false;
  int samples_ = 0;
  std::array<double, 3> mean_{128.0, 128.0, 128.0};
  std::array<double, 3> var_{100.0, 25.0, 25.0};
};

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__PARALLAX_OBJECT_DETECTOR_HPP_
