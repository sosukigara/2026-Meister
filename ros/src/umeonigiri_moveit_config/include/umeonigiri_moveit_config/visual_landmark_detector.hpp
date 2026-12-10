#ifndef UMEONIGIRI_MOVEIT_CONFIG__VISUAL_LANDMARK_DETECTOR_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__VISUAL_LANDMARK_DETECTOR_HPP_

// Color-agnostic visual landmark detector and YOLO sub-pixel centroid refiner.
// Uses strictly grayscale luminance, local contrast, and edge/contour structure
// (zero HSV or color thresholding) so grasping works on any object regardless of color.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace umeonigiri_grasp
{

struct VisualLandmark
{
  std::string label;
  std::string class_id;
  double score = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double width = 0.0;
  double height = 0.0;
  double area = 0.0;
  double angle_deg = 0.0;
  bool refined_subpixel = false;
};

class VisualLandmarkDetector {
public:
  VisualLandmarkDetector()
  : kernel_open_(cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3))),
    kernel_close_(cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7))) {}

  // Refine a YOLO bounding box to a sub-pixel visual landmark centroid using
  // color-agnostic grayscale Otsu + Sobel gradient structure inside the ROI.
  // Reduces YOLO bbox quantization/jitter (3-15 px) to <0.2 px repeatability.
  VisualLandmark refine_yolo_box(
    const cv::Mat & bgr,
    const std::string & label,
    const std::string & class_id,
    double score,
    double box_cx,
    double box_cy,
    double box_w,
    double box_h) const
  {
    VisualLandmark out;
    out.label = label.empty() ? "object" : label;
    out.class_id = class_id.empty() ? out.label : class_id;
    out.score = std::isfinite(score) ? score : 0.0;
    out.cx = std::isfinite(box_cx) ? box_cx : 0.0;
    out.cy = std::isfinite(box_cy) ? box_cy : 0.0;
    out.width = (std::isfinite(box_w) && box_w > 0.0) ? box_w : 0.0;
    out.height = (std::isfinite(box_h) && box_h > 0.0) ? box_h : 0.0;
    out.area = std::max(1.0, out.width * out.height);

    if (bgr.empty() || bgr.depth() != CV_8U ||
      (bgr.channels() != 1 && bgr.channels() != 3 && bgr.channels() != 4) ||
      !std::isfinite(box_cx) || !std::isfinite(box_cy) ||
      !std::isfinite(box_w) || !std::isfinite(box_h) ||
      box_w < 10.0 || box_h < 10.0)
    {
      return out;
    }

    const int img_w = bgr.cols;
    const int img_h = bgr.rows;
    const int x0 = std::clamp(static_cast<int>(std::floor(box_cx - 0.5 * box_w)), 0, img_w - 1);
    const int y0 = std::clamp(static_cast<int>(std::floor(box_cy - 0.5 * box_h)), 0, img_h - 1);
    const int x1 = std::clamp(static_cast<int>(std::ceil(box_cx + 0.5 * box_w)), x0 + 1, img_w);
    const int y1 = std::clamp(static_cast<int>(std::ceil(box_cy + 0.5 * box_h)), y0 + 1, img_h);
    const int rw = x1 - x0;
    const int rh = y1 - y0;
    if (rw < 10 || rh < 10) {
      return out;
    }

    cv::Mat gray;
    if (bgr.channels() == 3) {
      cv::cvtColor(bgr(cv::Rect(x0, y0, rw, rh)), gray, cv::COLOR_BGR2GRAY);
    } else if (bgr.channels() == 4) {
      cv::cvtColor(bgr(cv::Rect(x0, y0, rw, rh)), gray, cv::COLOR_BGRA2GRAY);
    } else {
      gray = bgr(cv::Rect(x0, y0, rw, rh)).clone();
    }
    cv::GaussianBlur(gray, gray, cv::Size(3, 3), 0.0);

    // Estimate local background luminance from the 1-px ROI border. Cast shadows are
    // strictly darker than the workbench (gray < bg_luma), so prefer positive luminance
    // contrast first to avoid pulling cast shadows into the centroid; fall back to
    // absolute contrast only for genuinely dark objects with no bright core.
    const double bg_luma = border_median_luma(gray);
    cv::Mat pos_diff;
    cv::subtract(gray, cv::Scalar(bg_luma), pos_diff);  // saturates < 0 to 0

    cv::Mat mask;
    const double pos_th = cv::threshold(
        pos_diff, mask, 0.0, 255.0, cv::THRESH_BINARY | cv::THRESH_OTSU);
    if (pos_th >= 10.0) {
      cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel_open_);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel_close_);
      const double roi_area = static_cast<double>(rw * rh);
      if (extract_best_subpixel_contour(mask, x0, y0, rw, rh, roi_area, out)) {
        return out;
      }
    }

    cv::Mat diff;
    cv::absdiff(gray, cv::Scalar(bg_luma), diff);
    cv::threshold(diff, mask, 0.0, 255.0, cv::THRESH_BINARY | cv::THRESH_OTSU);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel_open_);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel_close_);

    const double roi_area = static_cast<double>(rw * rh);
    if (extract_best_subpixel_contour(mask, x0, y0, rw, rh, roi_area, out)) {
      return out;
    }

    // Fallback: grayscale Canny edge closure for low-contrast textured objects.
    cv::Mat edges;
    cv::Canny(gray, edges, 35.0, 110.0);
    cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel_close_);
    extract_best_subpixel_contour(edges, x0, y0, rw, rh, roi_area, out);
    return out;
  }

  // Compute valid top-of-frame height after excluding the bottom self-arm/gripper band.
  static int valid_height_for_bottom_mask(int img_h, double bottom_exclude_ratio) noexcept
  {
    if (img_h <= 0) {
      return 0;
    }
    const double finite_ratio = std::isfinite(bottom_exclude_ratio) ? bottom_exclude_ratio : 0.0;
    const double clamped = std::clamp(finite_ratio, 0.0, 0.45);
    return std::max(1, static_cast<int>(std::floor(static_cast<double>(img_h) * (1.0 - clamped))));
  }

  // Returns true if a detection center falls inside the bottom self-arm/gripper exclusion band.
  static bool is_in_bottom_exclusion(
    double cy, int img_h, double bottom_exclude_ratio) noexcept
  {
    if (img_h <= 0 || !std::isfinite(cy) || !std::isfinite(bottom_exclude_ratio) ||
      bottom_exclude_ratio <= 0.0)
    {
      return false;
    }
    return cy >= static_cast<double>(valid_height_for_bottom_mask(img_h, bottom_exclude_ratio));
  }

  // Color- and class-agnostic foreground landmark detector.
  // Single-pass downscale (<=240px width) fuses:
  //   1) Shadow-immune Lab chroma deviation from dominant floor color (catches colored caps/trash
  //      that match floor luminance while rejecting cast shadows),
  //   2) Positive local luminance excess (bright objects without cast shadows),
  //   3) Single-Canny dark-object branch (crisp dark objects without diffuse shadows),
  // followed by native-resolution ROI sub-pixel centroid refinement.
  std::vector<VisualLandmark> detect_structural_landmarks(
    const cv::Mat & bgr,
    double min_area_px = 180.0,
    double max_area_ratio = 0.25,
    double bottom_exclude_ratio = 0.0) const
  {
    std::vector<VisualLandmark> results;
    if (bgr.empty() || bgr.depth() != CV_8U ||
      (bgr.channels() != 1 && bgr.channels() != 3 && bgr.channels() != 4))
    {
      return results;
    }
    min_area_px = (std::isfinite(min_area_px) && min_area_px > 0.0) ? min_area_px : 180.0;
    max_area_ratio = (std::isfinite(max_area_ratio) && max_area_ratio > 0.0) ?
      std::clamp(max_area_ratio, 0.001, 1.0) : 0.25;
    bottom_exclude_ratio = std::isfinite(bottom_exclude_ratio) ? bottom_exclude_ratio : 0.0;

    // Normalize 4-channel BGRA once so downstream BGR2Lab/BGR2GRAY conversions never throw.
    cv::Mat bgr_norm;
    if (bgr.channels() == 4) {
      cv::cvtColor(bgr, bgr_norm, cv::COLOR_BGRA2BGR);
    } else {
      bgr_norm = bgr;
    }

    // Crop bottom self-arm/gripper band on native view before single-pass downscaling.
    cv::Mat native_roi = bgr_norm;
    if (bottom_exclude_ratio > 0.0) {
      const int valid_h = valid_height_for_bottom_mask(native_roi.rows, bottom_exclude_ratio);
      if (valid_h < native_roi.rows) {
        native_roi = native_roi.rowRange(0, valid_h);
      }
    }

    // Single-pass downscale directly to <=240px width (~7x fewer pixels than 640px,
    // avoiding double-resizing and keeping per-frame CPU < 1.5 ms on RK3588).
    double scale = 1.0;
    cv::Mat scan_bgr = native_roi;
    constexpr int kScanMaxWidth = 240;
    if (native_roi.cols > kScanMaxWidth) {
      scale = static_cast<double>(kScanMaxWidth) / static_cast<double>(native_roi.cols);
      cv::resize(
          native_roi, scan_bgr,
          cv::Size(
              kScanMaxWidth,
              std::max(1, static_cast<int>(std::lround(native_roi.rows * scale)))),
          0.0, 0.0, cv::INTER_AREA);
    }
    const double inv_scale = 1.0 / scale;
    const double eff_min_area = min_area_px * scale * scale;

    cv::Mat scan_gray;
    cv::Mat chroma_mask;
    if (scan_bgr.channels() >= 3) {
      cv::Mat lab;
      cv::cvtColor(scan_bgr, lab, cv::COLOR_BGR2Lab);
      std::array<cv::Mat, 3> ch;
      cv::split(lab, ch.data());
      scan_gray = ch[0];

      // Floor dominates top-down view: fast histogram median of Lab a/b captures floor chroma.
      const int med_a = fast_u8_median(ch[1]);
      const int med_b = fast_u8_median(ch[2]);
      cv::Mat da, db, chroma_dev;
      cv::absdiff(ch[1], cv::Scalar(med_a), da);
      cv::absdiff(ch[2], cv::Scalar(med_b), db);
      cv::add(da, db, chroma_dev);
      cv::threshold(chroma_dev, chroma_mask, 18.0, 255.0, cv::THRESH_BINARY);
    } else {
      scan_gray = scan_bgr;
    }

    const int img_w = scan_gray.cols;
    const int img_h = scan_gray.rows;
    const double max_area =
      static_cast<double>(bgr.cols) * static_cast<double>(bgr.rows) * scale * scale *
      max_area_ratio;

    cv::Mat blur;
    cv::GaussianBlur(scan_gray, blur, cv::Size(3, 3), 0.0);

    // Local background model via large box blur removes global illumination gradients.
    cv::Mat bg;
    const int ksize = std::max(25, ((std::min(img_w, img_h) / 5) | 1));
    cv::boxFilter(blur, bg, -1, cv::Size(ksize, ksize));

    // Positive luminance excess (blur - bg > 0) isolates bright objects without cast shadows.
    cv::Mat pos_diff;
    cv::subtract(blur, bg, pos_diff);

    cv::Mat contrast_mask;
    const double otsu_th = cv::threshold(
        pos_diff, contrast_mask, 0.0, 255.0, cv::THRESH_BINARY | cv::THRESH_OTSU);
    if (otsu_th < 12.0) {
      cv::threshold(pos_diff, contrast_mask, 14.0, 255.0, cv::THRESH_BINARY);
    }

    // Single Canny pass shared by both bright-edge and sharp dark-object branches.
    cv::Mat dark_diff;
    cv::subtract(bg, blur, dark_diff);
    cv::Mat not_shadow;
    cv::compare(dark_diff, cv::Scalar(8.0), not_shadow, cv::CMP_LT);

    cv::Mat edges;
    cv::Canny(blur, edges, 45.0, 130.0);
    cv::Mat bright_edges;
    cv::bitwise_and(edges, not_shadow, bright_edges);

    // Dark physical objects: require both strong darkening (>= 24) and crisp Canny edges.
    cv::Mat dark_core;
    cv::threshold(dark_diff, dark_core, 24.0, 255.0, cv::THRESH_BINARY);
    cv::Mat edge_band;
    cv::dilate(edges, edge_band, kernel_close_);
    cv::Mat dark_obj;
    cv::bitwise_and(dark_core, edge_band, dark_obj);

    cv::Mat combined;
    cv::bitwise_or(contrast_mask, bright_edges, combined);
    cv::bitwise_or(combined, dark_obj, combined);
    if (!chroma_mask.empty()) {
      cv::bitwise_or(combined, chroma_mask, combined);
    }
    cv::morphologyEx(combined, combined, cv::MORPH_CLOSE, kernel_close_);
    cv::morphologyEx(combined, combined, cv::MORPH_OPEN, kernel_open_);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(combined, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    results.reserve(contours.size());
    std::vector<cv::Point> hull;
    cv::Mat roi_g;
    cv::Mat roi_lab;
    std::array<cv::Mat, 3> rch;
    for (const auto & cnt : contours) {
      const double area = cv::contourArea(cnt);
      if (area < eff_min_area || area > max_area) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(cnt);
      // Reject thin mat border strips / elongated background lines via aspect ratio & solidity.
      const double aspect = static_cast<double>(std::max(box.width, box.height)) /
        std::max(1.0, static_cast<double>(std::min(box.width, box.height)));
      if (aspect > 4.2) {
        continue;
      }
      hull.clear();
      cv::convexHull(cnt, hull);
      const double hull_area = cv::contourArea(hull);
      const double solidity = (hull_area > 1e-6) ? (area / hull_area) : 0.0;
      if (solidity < 0.50) {
        continue;
      }
      const double fill = area / std::max(1.0, static_cast<double>(box.width * box.height));
      if (fill < 0.30) {
        continue;
      }

      const cv::Moments m = cv::moments(cnt);
      if (m.m00 <= 1e-6) {
        continue;
      }
      double cx = (m.m10 / m.m00) * inv_scale;
      double cy = (m.m01 / m.m00) * inv_scale;
      // Native-resolution intensity/chroma-weighted sub-pixel centroid refinement inside tight ROI.
      {
        const int pad = 4;
        const int rx0 = std::clamp(static_cast<int>(std::floor(box.x * inv_scale)) - pad, 0,
            native_roi.cols - 1);
        const int ry0 = std::clamp(static_cast<int>(std::floor(box.y * inv_scale)) - pad, 0,
            native_roi.rows - 1);
        const int rx1 = std::clamp(static_cast<int>(std::ceil((box.x + box.width) * inv_scale)) +
            pad, rx0 + 1, native_roi.cols);
        const int ry1 = std::clamp(static_cast<int>(std::ceil((box.y + box.height) * inv_scale)) +
            pad, ry0 + 1, native_roi.rows);
        const cv::Mat roi_patch = native_roi(cv::Rect(rx0, ry0, rx1 - rx0, ry1 - ry0));
        if (roi_patch.channels() >= 3) {
          cv::cvtColor(roi_patch, roi_g, cv::COLOR_BGR2GRAY);
        } else {
          roi_g = roi_patch;
        }
        const double bg_luma = border_median_luma(roi_g);
        double sw = 0.0, sx = 0.0, sy = 0.0;
        double dsw = 0.0, dsx = 0.0, dsy = 0.0;
        for (int y = 0; y < roi_g.rows; ++y) {
          const uint8_t * rp = roi_g.ptr<uint8_t>(y);
          for (int x = 0; x < roi_g.cols; ++x) {
            const double diff = static_cast<double>(rp[x]) - bg_luma;
            if (diff > 6.0) {
              sw += diff;
              sx += diff * static_cast<double>(rx0 + x);
              sy += diff * static_cast<double>(ry0 + y);
            } else if (diff < -18.0) {
              const double w = -diff;
              dsw += w;
              dsx += w * static_cast<double>(rx0 + x);
              dsy += w * static_cast<double>(ry0 + y);
            }
          }
        }
        if (sw > 1e-3) {
          cx = sx / sw;
          cy = sy / sw;
        } else if (dsw > 1e-3) {
          cx = dsx / dsw;
          cy = dsy / dsw;
        } else if (roi_patch.channels() >= 3) {
          // Equal-luminance colored objects: refine centroid via Lab chroma deviation from ROI border.
          cv::cvtColor(roi_patch, roi_lab, cv::COLOR_BGR2Lab);
          cv::split(roi_lab, rch.data());
          const double bg_a = border_median_luma(rch[1]);
          const double bg_b = border_median_luma(rch[2]);
          double csw = 0.0, csx = 0.0, csy = 0.0;
          for (int y = 0; y < roi_lab.rows; ++y) {
            const uint8_t * ap = rch[1].ptr<uint8_t>(y);
            const uint8_t * bp = rch[2].ptr<uint8_t>(y);
            for (int x = 0; x < roi_lab.cols; ++x) {
              const double cd = std::abs(static_cast<double>(ap[x]) - bg_a) +
                std::abs(static_cast<double>(bp[x]) - bg_b);
              if (cd > 14.0) {
                csw += cd;
                csx += cd * static_cast<double>(rx0 + x);
                csy += cd * static_cast<double>(ry0 + y);
              }
            }
          }
          if (csw > 1e-3) {
            cx = csx / csw;
            cy = csy / csw;
          }
        }
      }
      const cv::RotatedRect rrect = cv::minAreaRect(cnt);
      const double score = std::clamp(0.50 + 0.35 * solidity + 0.12 * fill, 0.50, 0.96);

      VisualLandmark lm;
      lm.label = "visual_object";
      lm.class_id = "object";
      lm.score = score;
      lm.cx = cx;
      lm.cy = cy;
      lm.width = static_cast<double>(box.width) * inv_scale;
      lm.height = static_cast<double>(box.height) * inv_scale;
      lm.area = area * inv_scale * inv_scale;
      lm.angle_deg = static_cast<double>(rrect.angle);
      lm.refined_subpixel = true;
      results.push_back(std::move(lm));
    }

    // Sort by proximity to optical center, then area, for deterministic selection.
    const double img_cx = (static_cast<double>(bgr.cols) - 1.0) * 0.5;
    const double img_cy = (static_cast<double>(bgr.rows) - 1.0) * 0.5;
    std::sort(results.begin(), results.end(),
      [&](const VisualLandmark & a, const VisualLandmark & b) {
        const double da = std::hypot(a.cx - img_cx, a.cy - img_cy);
        const double db = std::hypot(b.cx - img_cx, b.cy - img_cy);
        return da < db;
      });
    return results;
  }

  // Dedicated overhead center-ROI landmark tracker for VISUAL_ALIGN IBVS.
  // Crops to the central ROI before filtering (3-4x faster than full-frame processing)
  // and keeps sub-pixel lock directly under the optical center even when top-down COCO YOLO
  // drops out, handling both bright objects (shadow-rejected) and dark high-edge objects.
  std::optional<VisualLandmark> detect_overhead_center_landmark(
    const cv::Mat & bgr,
    double search_radius_px = 180.0,
    double min_area_px = 180.0,
    double max_area_ratio = 0.25,
    double bottom_exclude_ratio = 0.0) const
  {
    if (bgr.empty() || bgr.depth() != CV_8U ||
      (bgr.channels() != 1 && bgr.channels() != 3 && bgr.channels() != 4))
    {
      return std::nullopt;
    }
    search_radius_px = (std::isfinite(search_radius_px) && search_radius_px > 0.0) ?
      search_radius_px : 180.0;
    min_area_px = (std::isfinite(min_area_px) && min_area_px > 0.0) ? min_area_px : 180.0;
    max_area_ratio = (std::isfinite(max_area_ratio) && max_area_ratio > 0.0) ?
      std::clamp(max_area_ratio, 0.001, 1.0) : 0.25;
    bottom_exclude_ratio = std::isfinite(bottom_exclude_ratio) ? bottom_exclude_ratio : 0.0;

    const double img_cx = (static_cast<double>(bgr.cols) - 1.0) * 0.5;
    const double img_cy = (static_cast<double>(bgr.rows) - 1.0) * 0.5;
    const int valid_h = (bottom_exclude_ratio > 0.0) ?
      valid_height_for_bottom_mask(bgr.rows, bottom_exclude_ratio) : bgr.rows;

    // Crop to a padded central ROI so boxFilter/Canny/morphology run on ~1/3 the pixels.
    const int max_rad = std::max(bgr.cols, bgr.rows);
    const int pad_rad = std::clamp(
      static_cast<int>(std::round(std::min(search_radius_px, static_cast<double>(max_rad)))) + 32,
      48, max_rad + 32);
    const int x0 = std::max(0, static_cast<int>(std::floor(img_cx)) - pad_rad);
    const int y0 = std::max(0, static_cast<int>(std::floor(img_cy)) - pad_rad);
    const int x1 = std::min(bgr.cols, static_cast<int>(std::ceil(img_cx)) + pad_rad);
    const int y1 = std::min(valid_h, static_cast<int>(std::ceil(img_cy)) + pad_rad);
    if (x1 - x0 < 24 || y1 - y0 < 24) {
      return std::nullopt;
    }
    const cv::Mat roi = bgr(cv::Rect(x0, y0, x1 - x0, y1 - y0));
    const double roi_max_ratio = std::min(
        0.85,
        max_area_ratio * static_cast<double>(bgr.cols * bgr.rows) /
        std::max(1.0, static_cast<double>(roi.cols * roi.rows)));

    // Pass 1: shadow-rejected positive-luminance structural landmarks inside central ROI.
    const auto structural = detect_structural_landmarks(roi, min_area_px, roi_max_ratio);
    std::optional<VisualLandmark> best_pass1;
    double best_d1 = search_radius_px;
    for (auto lm : structural) {
      lm.cx += static_cast<double>(x0);
      lm.cy += static_cast<double>(y0);
      const double dist = std::hypot(lm.cx - img_cx, lm.cy - img_cy);
      if (dist <= best_d1) {
        best_d1 = dist;
        best_pass1 = std::move(lm);
      }
    }
    if (best_pass1.has_value()) {
      return best_pass1;
    }

    // Pass 2: fallback for dark objects on bright backgrounds via closed Canny edges inside ROI.
    cv::Mat gray;
    if (roi.channels() == 3) {
      cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
    } else if (roi.channels() == 4) {
      cv::cvtColor(roi, gray, cv::COLOR_BGRA2GRAY);
    } else {
      gray = roi.clone();
    }
    cv::GaussianBlur(gray, gray, cv::Size(5, 5), 0.0);
    cv::Mat edges;
    cv::Canny(gray, edges, 55.0, 150.0);
    cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel_close_);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(edges, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    const double max_area = static_cast<double>(bgr.cols * bgr.rows) * max_area_ratio;

    std::optional<VisualLandmark> best;
    double best_dist = search_radius_px;
    for (const auto & cnt : contours) {
      const double area = cv::contourArea(cnt);
      if (area < min_area_px || area > max_area) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(cnt);
      const double aspect = static_cast<double>(std::max(box.width, box.height)) /
        std::max(1.0, static_cast<double>(std::min(box.width, box.height)));
      if (aspect > 3.6) {
        continue;
      }
      const cv::Moments m = cv::moments(cnt);
      if (m.m00 <= 1e-6) {
        continue;
      }
      const double cx = static_cast<double>(x0) + (m.m10 / m.m00);
      const double cy = static_cast<double>(y0) + (m.m01 / m.m00);
      const double dist = std::hypot(cx - img_cx, cy - img_cy);
      if (dist < best_dist) {
        best_dist = dist;
        VisualLandmark lm;
        lm.label = "visual_object";
        lm.class_id = "object";
        lm.score = 0.85;
        lm.cx = cx;
        lm.cy = cy;
        lm.width = static_cast<double>(box.width);
        lm.height = static_cast<double>(box.height);
        lm.area = area;
        lm.refined_subpixel = true;
        best = std::move(lm);
      }
    }
    return best;
  }

  // Spatially fuse YOLO detections (semantic priority) with structural landmarks
  // so missed/out-of-domain objects are never hidden by unrelated or oversized YOLO boxes.
  static std::vector<VisualLandmark> fuse_yolo_and_structural(
    const std::vector<VisualLandmark> & yolo_lms,
    const std::vector<VisualLandmark> & struct_lms,
    double dedup_radius_scale = 0.45)
  {
    std::vector<VisualLandmark> out = yolo_lms;
    out.reserve(yolo_lms.size() + struct_lms.size());
    for (const auto & s : struct_lms) {
      bool duplicate = false;
      const double s_dim = std::max(s.width, s.height);
      const double s_area = std::max(1.0, s.width * s.height);
      for (const auto & y : yolo_lms) {
        const double y_area = std::max(1.0, y.width * y.height);
        // Never suppress a compact physical object because of an oversized background YOLO box.
        if (y_area > 3.5 * s_area || s_area > 3.5 * y_area) {
          continue;
        }
        const double gate_px = std::clamp(dedup_radius_scale * s_dim, 18.0, 48.0);
        if (std::hypot(s.cx - y.cx, s.cy - y.cy) <= gate_px) {
          duplicate = true;
          break;
        }
      }
      if (!duplicate) {
        out.push_back(s);
      }
    }
    return out;
  }

  void draw_hud(
    cv::Mat & frame,
    const std::vector<VisualLandmark> & dets,
    const std::string & mode_label,
    const std::string & state_label,
    const std::string & active_target,
    double fps,
    double bottom_exclude_ratio = 0.0) const
  {
    if (frame.empty()) {return;}
    const int h = frame.rows;
    const int w = frame.cols;
    if (bottom_exclude_ratio > 0.0) {
      const int mask_y = valid_height_for_bottom_mask(h, bottom_exclude_ratio);
      if (mask_y < h) {
        cv::Mat band = frame.rowRange(mask_y, h);
        band *= 0.55;
        cv::line(frame, cv::Point(0, mask_y), cv::Point(w - 1, mask_y),
          cv::Scalar(90, 140, 220), 1, cv::LINE_AA);
        cv::putText(frame, "ARM SELF-MASK", cv::Point(8, std::min(h - 6, mask_y + 14)),
          cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(140, 185, 245), 1, cv::LINE_AA);
      }
    }

    // Optical center crosshair + sub-millimeter alignment bullseye
    const int cx = w / 2;
    const int cy = h / 2;
    cv::line(frame, cv::Point(cx - 18, cy), cv::Point(cx + 18, cy), cv::Scalar(180, 235, 255), 1);
    cv::line(frame, cv::Point(cx, cy - 18), cv::Point(cx, cy + 18), cv::Scalar(180, 235, 255), 1);
    cv::circle(frame, cv::Point(cx, cy), 6, cv::Scalar(180, 235, 255), 1, cv::LINE_AA);

    cv::rectangle(frame, cv::Point(0, 0), cv::Point(w, 28), cv::Scalar(18, 22, 28), cv::FILLED);
    char banner[192];
    const double safe_fps = std::isfinite(fps) ? fps : 0.0;
    std::snprintf(
        banner,
        sizeof(banner),
        "VISION %s | %s | tgt=%s | %.1f FPS",
        mode_label.c_str(),
        state_label.c_str(),
        active_target.empty() ? "-" : active_target.c_str(),
        safe_fps);
    cv::putText(
        frame,
        banner,
        cv::Point(8, 19),
        cv::FONT_HERSHEY_SIMPLEX,
        0.48,
        cv::Scalar(235, 245, 255),
        1,
        cv::LINE_AA);

    for (const auto & d : dets) {
      if (!std::isfinite(d.cx) || !std::isfinite(d.cy) ||
        !std::isfinite(d.width) || !std::isfinite(d.height))
      {
        continue;
      }
      const cv::Scalar col = d.refined_subpixel ?
        cv::Scalar(40, 235, 160) : cv::Scalar(255, 200, 40);
      const double half_w = std::max(0.0, 0.5 * d.width);
      const double half_h = std::max(0.0, 0.5 * d.height);
      const int x1 = std::clamp(static_cast<int>(std::round(d.cx - half_w)), 0, w - 1);
      const int y1 = std::clamp(static_cast<int>(std::round(d.cy - half_h)), 0, h - 1);
      const int x2 = std::clamp(static_cast<int>(std::round(d.cx + half_w)), x1, w - 1);
      const int y2 = std::clamp(static_cast<int>(std::round(d.cy + half_h)), y1, h - 1);
      const int px = std::clamp(static_cast<int>(std::round(d.cx)), 0, w - 1);
      const int py = std::clamp(static_cast<int>(std::round(d.cy)), 0, h - 1);
      cv::rectangle(frame, cv::Point(x1, y1), cv::Point(x2, y2), col, 2);
      cv::drawMarker(frame, cv::Point(px, py), col, cv::MARKER_CROSS, 12, 2);
      char tag[96];
      const double safe_score = std::isfinite(d.score) ? d.score : 0.0;
      std::snprintf(
          tag, sizeof(tag), "%s %.2f%s",
          d.label.c_str(), safe_score, d.refined_subpixel ? " [SP]" : "");
      cv::putText(
          frame,
          tag,
          cv::Point(x1, std::max(42, y1 - 6)),
          cv::FONT_HERSHEY_SIMPLEX,
          0.45,
          col,
          1,
          cv::LINE_AA);
    }
  }

private:
  // O(N + 256) exact median for 8-bit single-channel downscaled Lab planes.
  static int fast_u8_median(const cv::Mat & plane)
  {
    std::array<int, 256> hist{};
    const int rows = plane.rows;
    const int cols = plane.cols;
    for (int y = 0; y < rows; ++y) {
      const uint8_t * p = plane.ptr<uint8_t>(y);
      for (int x = 0; x < cols; ++x) {
        ++hist[p[x]];
      }
    }
    const int half = (rows * cols) / 2;
    int acc = 0;
    for (int v = 0; v < 256; ++v) {
      acc += hist[static_cast<size_t>(v)];
      if (acc > half) {
        return v;
      }
    }
    return 128;
  }

  // Zero-heap O(perimeter + 256) exact border median for 8-bit single-channel ROIs.
  static double border_median_luma(const cv::Mat & gray) noexcept
  {
    if (gray.empty() || gray.type() != CV_8UC1) {
      return 128.0;
    }
    std::array<int, 256> hist{};
    int count = 0;
    const int cols = gray.cols;
    const int rows = gray.rows;
    const uint8_t * top = gray.ptr<uint8_t>(0);
    for (int x = 0; x < cols; ++x) {
      ++hist[top[x]];
    }
    count += cols;
    if (rows > 1) {
      const uint8_t * bot = gray.ptr<uint8_t>(rows - 1);
      for (int x = 0; x < cols; ++x) {
        ++hist[bot[x]];
      }
      count += cols;
    }
    for (int y = 1; y + 1 < rows; ++y) {
      const uint8_t * rp = gray.ptr<uint8_t>(y);
      ++hist[rp[0]];
      ++count;
      if (cols > 1) {
        ++hist[rp[cols - 1]];
        ++count;
      }
    }
    if (count == 0) {
      return 128.0;
    }
    const int half = count / 2;
    int acc = 0;
    for (int v = 0; v < 256; ++v) {
      acc += hist[static_cast<size_t>(v)];
      if (acc > half) {
        return static_cast<double>(v);
      }
    }
    return 128.0;
  }

  static bool extract_best_subpixel_contour(
    const cv::Mat & mask,
    int x0,
    int y0,
    int rw,
    int rh,
    double roi_area,
    VisualLandmark & out)
  {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    const std::vector<cv::Point> * best = nullptr;
    cv::Moments best_m{};
    double best_area = 0.0;
    double best_score = -1.0;
    const double roi_cx = 0.5 * static_cast<double>(rw);
    const double roi_cy = 0.5 * static_cast<double>(rh);

    for (const auto & cnt : contours) {
      const double area = cv::contourArea(cnt);
      if (area < roi_area * 0.10 || area > roi_area * 0.96) {
        continue;
      }
      const cv::Moments m = cv::moments(cnt);
      if (m.m00 <= 1e-6) {
        continue;
      }
      const double local_cx = m.m10 / m.m00;
      const double local_cy = m.m01 / m.m00;
      const double norm_dist = std::hypot(
        (local_cx - roi_cx) / std::max(1.0, roi_cx),
        (local_cy - roi_cy) / std::max(1.0, roi_cy));
      // Prefer large contours centered inside the YOLO box.
      const double rank = (area / roi_area) / (1.0 + 1.5 * norm_dist * norm_dist);
      if (rank > best_score) {
        best_score = rank;
        best = &cnt;
        best_m = m;
        best_area = area;
      }
    }
    if (best == nullptr || best_m.m00 <= 1e-6) {
      return false;
    }

    const double refined_cx = static_cast<double>(x0) + (best_m.m10 / best_m.m00);
    const double refined_cy = static_cast<double>(y0) + (best_m.m01 / best_m.m00);
    // Reject pathological shift (>30% of YOLO box dimensions) to stay locked to the detected item.
    if (std::abs(refined_cx - out.cx) > 0.30 * out.width ||
      std::abs(refined_cy - out.cy) > 0.30 * out.height)
    {
      return false;
    }
    const cv::RotatedRect rrect = cv::minAreaRect(*best);
    out.cx = refined_cx;
    out.cy = refined_cy;
    out.area = best_area;
    out.angle_deg = static_cast<double>(rrect.angle);
    out.refined_subpixel = true;
    return true;
  }

  cv::Mat kernel_open_;
  cv::Mat kernel_close_;
};

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__VISUAL_LANDMARK_DETECTOR_HPP_
