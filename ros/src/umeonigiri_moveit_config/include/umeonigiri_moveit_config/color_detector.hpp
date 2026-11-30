#ifndef UMEONIGIRI_MOVEIT_CONFIG__COLOR_DETECTOR_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__COLOR_DETECTOR_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace umeonigiri_grasp
{

struct ColorDetection
{
  std::string label;
  std::string class_id;
  double score = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double width = 0.0;
  double height = 0.0;
  double area = 0.0;
};

struct HsvRange
{
  cv::Scalar lo;
  cv::Scalar hi;
};

struct ColorProfile
{
  std::string label;
  std::string class_id;
  std::vector<HsvRange> hsv_ranges;
  cv::Scalar bgr_color;
};

inline std::vector<ColorProfile> default_color_profiles()
{
  return {
    ColorProfile{
      "grasp_red_can",
      "bottle",
      {
        HsvRange{cv::Scalar(0, 110, 70), cv::Scalar(8, 255, 255)},
        HsvRange{cv::Scalar(170, 110, 70), cv::Scalar(180, 255, 255)},
      },
      cv::Scalar(45, 55, 240),
    },
    ColorProfile{
      "grasp_green_bottle",
      "bottle",
      {
        HsvRange{cv::Scalar(42, 90, 60), cv::Scalar(85, 255, 255)},
      },
      cv::Scalar(55, 220, 80),
    },
    ColorProfile{
      "grasp_orange_box",
      "book",
      {
        HsvRange{cv::Scalar(10, 120, 90), cv::Scalar(26, 255, 255)},
      },
      cv::Scalar(20, 150, 255),
    },
  };
}

class FastColorDetector {
public:
  FastColorDetector()
  : profiles_(default_color_profiles()),
    kernel_(cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3))) {}

  const std::vector<ColorProfile> & profiles() const noexcept {return profiles_;}

  std::vector<ColorDetection> detect(
    const cv::Mat & bgr,
    double min_area_px = 250.0,
    double max_area_ratio = 0.35,
    int downsample = 2) const
  {
    std::vector<ColorDetection> results;
    if (bgr.empty() || bgr.channels() < 3) {
      return results;
    }

    const int img_h = bgr.rows;
    const int img_w = bgr.cols;
    int scale = std::max(1, downsample);
    if (scale > 1 && (img_w < 320 || img_h < 240)) {
      scale = 1;
    }

    // Reuse scratch buffers across frames to avoid per-frame OpenCV heap allocations.
    thread_local cv::Mat work_buf;
    thread_local cv::Mat hsv_buf;
    thread_local cv::Mat mask_buf;
    thread_local cv::Mat part_buf;
    thread_local cv::Mat roi_hsv_buf;
    thread_local cv::Mat roi_mask_buf;

    const cv::Mat * work_ptr = &bgr;
    if (scale > 1) {
      cv::resize(bgr, work_buf, cv::Size(img_w / scale, img_h / scale), 0.0, 0.0,
          cv::INTER_NEAREST);
      work_ptr = &work_buf;
    }

    const double scale_f = static_cast<double>(scale);
    const double scale_area = scale_f * scale_f;
    const double min_area_s = min_area_px / scale_area;
    const double max_area_s = static_cast<double>(work_ptr->rows * work_ptr->cols) * max_area_ratio;
    const double max_area_full = static_cast<double>(img_h * img_w) * max_area_ratio;

    cv::cvtColor(*work_ptr, hsv_buf, cv::COLOR_BGR2HSV);

    results.reserve(profiles_.size());
    for (const auto & prof : profiles_) {
      if (!threshold_hsv_into(hsv_buf, prof.hsv_ranges, mask_buf, part_buf)) {continue;}

      cv::morphologyEx(mask_buf, mask_buf, cv::MORPH_OPEN, kernel_);
      cv::morphologyEx(mask_buf, mask_buf, cv::MORPH_CLOSE, kernel_);

      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask_buf, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      if (contours.empty()) {continue;}

      MergedRegion coarse;
      if (!merge_contours(contours, std::max(12.0, min_area_s * 0.12), coarse)) {continue;}
      if (coarse.area < min_area_s || coarse.area > max_area_s) {continue;}

      // Full-resolution ROI refinement for sub-pixel centroid accuracy (< 0.1 px).
      if (scale > 1) {
        constexpr int kPad = 6;
        const int rx1 = std::max(0, coarse.x1 * scale - kPad);
        const int ry1 = std::max(0, coarse.y1 * scale - kPad);
        const int rx2 = std::min(img_w, coarse.x2 * scale + kPad);
        const int ry2 = std::min(img_h, coarse.y2 * scale + kPad);
        if (rx2 > rx1 + 4 && ry2 > ry1 + 4) {
          cv::cvtColor(bgr(cv::Rect(rx1, ry1, rx2 - rx1, ry2 - ry1)), roi_hsv_buf,
            cv::COLOR_BGR2HSV);
          if (threshold_hsv_into(roi_hsv_buf, prof.hsv_ranges, roi_mask_buf, part_buf)) {
            cv::morphologyEx(roi_mask_buf, roi_mask_buf, cv::MORPH_OPEN, kernel_);
            cv::morphologyEx(roi_mask_buf, roi_mask_buf, cv::MORPH_CLOSE, kernel_);
            std::vector<std::vector<cv::Point>> roi_cnts;
            cv::findContours(roi_mask_buf, roi_cnts, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            MergedRegion fine;
            if (merge_contours(roi_cnts, std::max(24.0, min_area_px * 0.10), fine) &&
              fine.area >= min_area_px && fine.area <= max_area_full)
            {
              const double fw = static_cast<double>(fine.x2 - fine.x1);
              const double fh = static_cast<double>(fine.y2 - fine.y1);
              double cx = static_cast<double>(rx1 + fine.x1) + (fw - 1.0) * 0.5;
              double cy = static_cast<double>(ry1 + fine.y1) + (fh - 1.0) * 0.5;
              if (fine.count == 1) {
                const cv::Moments m = cv::moments(roi_cnts[fine.primary_idx]);
                if (m.m00 > 1e-6) {
                  cx = static_cast<double>(rx1) + (m.m10 / m.m00);
                  cy = static_cast<double>(ry1) + (m.m01 / m.m00);
                }
              }
              const double fill = std::min(1.0, fine.area / std::max(1.0, fw * fh));
              const double score = std::clamp(0.55 + 0.40 * fill, 0.55, 0.98);
              results.push_back(
                  ColorDetection{prof.label, prof.class_id, score, cx, cy, fw, fh, fine.area});
              continue;
            }
          }
        }
      }

      const double ws = static_cast<double>(coarse.x2 - coarse.x1);
      const double hs = static_cast<double>(coarse.y2 - coarse.y1);
      double cxs = static_cast<double>(coarse.x1) + (ws - 1.0) * 0.5;
      double cys = static_cast<double>(coarse.y1) + (hs - 1.0) * 0.5;
      if (coarse.count == 1) {
        const cv::Moments m = cv::moments(contours[coarse.primary_idx]);
        if (m.m00 > 1e-6) {
          cxs = m.m10 / m.m00;
          cys = m.m01 / m.m00;
        }
      }
      const double fill = std::min(1.0, coarse.area / std::max(1.0, ws * hs));
      const double score = std::clamp(0.55 + 0.40 * fill, 0.55, 0.98);
      results.push_back(ColorDetection{
          prof.label,
          prof.class_id,
          score,
          cxs * scale_f,
          cys * scale_f,
          ws * scale_f,
          hs * scale_f,
          coarse.area * scale_area,
      });
    }
    return results;
  }

  cv::Scalar color_for_label(const std::string & label) const
  {
    for (const auto & p : profiles_) {
      if (p.label == label) {return p.bgr_color;}
    }
    return cv::Scalar(0, 230, 255);
  }

  void draw_hud(
    cv::Mat & frame,
    const std::vector<ColorDetection> & dets,
    const std::string & mode_label,
    const std::string & state_label,
    const std::string & active_target,
    double fps) const
  {
    if (frame.empty()) {return;}
    const int h = frame.rows;
    const int w = frame.cols;

    // Crosshair at optical center
    const int cx = w / 2;
    const int cy = h / 2;
    cv::line(frame, cv::Point(cx - 14, cy), cv::Point(cx + 14, cy), cv::Scalar(200, 220, 230), 1);
    cv::line(frame, cv::Point(cx, cy - 14), cv::Point(cx, cy + 14), cv::Scalar(200, 220, 230), 1);

    // Top status bar
    cv::rectangle(frame, cv::Point(0, 0), cv::Point(w, 28), cv::Scalar(18, 22, 28), cv::FILLED);
    char banner[192];
    std::snprintf(
        banner,
        sizeof(banner),
        "C++ %s | %s | tgt=%s | %.1f FPS",
        mode_label.c_str(),
        state_label.c_str(),
        active_target.empty() ? "-" : active_target.c_str(),
        fps);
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
      const cv::Scalar col = color_for_label(d.label);
      const int x1 = std::max(0, static_cast<int>(std::round(d.cx - 0.5 * d.width)));
      const int y1 = std::max(0, static_cast<int>(std::round(d.cy - 0.5 * d.height)));
      const int x2 = std::min(w - 1, static_cast<int>(std::round(d.cx + 0.5 * d.width)));
      const int y2 = std::min(h - 1, static_cast<int>(std::round(d.cy + 0.5 * d.height)));
      const int thickness = (d.label == active_target) ? 3 : 2;
      cv::rectangle(frame, cv::Point(x1, y1), cv::Point(x2, y2), col, thickness);
      cv::circle(
          frame,
          cv::Point(static_cast<int>(std::round(d.cx)), static_cast<int>(std::round(d.cy))),
          4,
          col,
          cv::FILLED);
      char tag[96];
      std::snprintf(tag, sizeof(tag), "%s %.2f", d.label.c_str(), d.score);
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
  struct MergedRegion
  {
    double area = 0.0;
    int x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    size_t count = 0;
    size_t primary_idx = 0;
  };

  static bool threshold_hsv_into(
    const cv::Mat & hsv,
    const std::vector<HsvRange> & ranges,
    cv::Mat & mask,
    cv::Mat & part)
  {
    if (ranges.empty()) {
      return false;
    }
    cv::inRange(hsv, ranges[0].lo, ranges[0].hi, mask);
    for (size_t i = 1; i < ranges.size(); ++i) {
      cv::inRange(hsv, ranges[i].lo, ranges[i].hi, part);
      cv::bitwise_or(mask, part, mask);
    }
    return !mask.empty();
  }

  static bool merge_contours(
    const std::vector<std::vector<cv::Point>> & contours,
    double min_frag_area,
    MergedRegion & out)
  {
    struct Entry
    {
      double area;
      cv::Rect box;
      size_t idx;
    };
    std::vector<Entry> scored;
    scored.reserve(contours.size());
    for (size_t i = 0; i < contours.size(); ++i) {
      const double a = cv::contourArea(contours[i]);
      if (a >= min_frag_area) {
        scored.push_back(Entry{a, cv::boundingRect(contours[i]), i});
      }
    }
    if (scored.empty()) {return false;}
    std::sort(scored.begin(), scored.end(), [](const Entry & a, const Entry & b) {
        return a.area > b.area;
    });

    out.area = scored[0].area;
    out.x1 = scored[0].box.x;
    out.y1 = scored[0].box.y;
    out.x2 = scored[0].box.x + scored[0].box.width;
    out.y2 = scored[0].box.y + scored[0].box.height;
    out.count = 1;
    out.primary_idx = scored[0].idx;

    const double gap_x = std::max(10.0, static_cast<double>(out.x2 - out.x1) * 0.45);
    const double gap_y =
      std::max(16.0, static_cast<double>(std::max(out.x2 - out.x1, out.y2 - out.y1)) * 0.85);
    for (size_t i = 1; i < scored.size(); ++i) {
      const int bx1 = scored[i].box.x;
      const int by1 = scored[i].box.y;
      const int bx2 = bx1 + scored[i].box.width;
      const int by2 = by1 + scored[i].box.height;
      if (bx1 <= out.x2 + gap_x && bx2 >= out.x1 - gap_x &&
        by1 <= out.y2 + gap_y && by2 >= out.y1 - gap_y)
      {
        out.x1 = std::min(out.x1, bx1);
        out.y1 = std::min(out.y1, by1);
        out.x2 = std::max(out.x2, bx2);
        out.y2 = std::max(out.y2, by2);
        out.area += scored[i].area;
        ++out.count;
      }
    }
    return true;
  }

  std::vector<ColorProfile> profiles_;
  cv::Mat kernel_;
};

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__COLOR_DETECTOR_HPP_
