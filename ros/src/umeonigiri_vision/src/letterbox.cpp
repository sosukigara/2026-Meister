// SPDX-License-Identifier: MIT
#include "umeonigiri_vision/letterbox.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace umeonigiri_vision {
namespace {

int RoundHalfToEven(double v) {
  return static_cast<int>(std::nearbyint(v));
}

}  // namespace

LetterboxResult LetterboxInto(const cv::Mat& image, cv::Mat& canvas, int side,
                              int color) {
  if (image.empty()) {
    throw std::invalid_argument("letterbox: 入力画像が空です");
  }
  if (image.type() != CV_8UC3) {
    throw std::invalid_argument("letterbox: 入力画像は CV_8UC3 である必要があります");
  }
  if (side <= 0) {
    throw std::invalid_argument("letterbox: 出力辺長は正でなければなりません");
  }

  const int h = image.rows;
  const int w = image.cols;
  LetterboxResult out;
  out.ratio = std::min(static_cast<double>(side) / h,
                       static_cast<double>(side) / w);
  const int new_h = std::min(side, RoundHalfToEven(h * out.ratio));
  const int new_w = std::min(side, RoundHalfToEven(w * out.ratio));
  if (new_h < 1 || new_w < 1) {
    throw std::invalid_argument(
        "letterbox: 縦横比が大きすぎて縮小後の短辺が 0 になります (" +
        std::to_string(w) + "x" + std::to_string(h) + " -> " +
        std::to_string(new_w) + "x" + std::to_string(new_h) + ")");
  }
  out.pad_h = (side - new_h) / 2;
  out.pad_w = (side - new_w) / 2;

  if (canvas.rows != side || canvas.cols != side || canvas.type() != CV_8UC3) {
    canvas.create(side, side, CV_8UC3);
  }

  const cv::Rect roi(out.pad_w, out.pad_h, new_w, new_h);
  cv::Mat dst_roi = canvas(roi);
  if (new_h == h && new_w == w) {
    image.copyTo(dst_roi);
  } else {
    cv::resize(image, dst_roi, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
  }

  const uint8_t fill_byte = static_cast<uint8_t>(std::clamp(color, 0, 255));
  const int bottom_y = out.pad_h + new_h;
  const int bottom_h = side - bottom_y;
  const int right_x = out.pad_w + new_w;
  const int right_w = side - right_x;

  if (canvas.isContinuous()) {
    const std::size_t row_bytes = static_cast<std::size_t>(side) * 3U;
    uint8_t* const base = canvas.ptr<uint8_t>(0);
    if (out.pad_h > 0) {
      std::memset(base, fill_byte, static_cast<std::size_t>(out.pad_h) * row_bytes);
    }
    if (bottom_h > 0) {
      std::memset(base + static_cast<std::size_t>(bottom_y) * row_bytes, fill_byte,
                  static_cast<std::size_t>(bottom_h) * row_bytes);
    }
    if (out.pad_w > 0 || right_w > 0) {
      const std::size_t left_bytes = static_cast<std::size_t>(out.pad_w) * 3U;
      const std::size_t right_off = static_cast<std::size_t>(right_x) * 3U;
      const std::size_t right_bytes = static_cast<std::size_t>(right_w) * 3U;
      for (int y = out.pad_h; y < bottom_y; ++y) {
        uint8_t* row = base + static_cast<std::size_t>(y) * row_bytes;
        if (left_bytes > 0) std::memset(row, fill_byte, left_bytes);
        if (right_bytes > 0) std::memset(row + right_off, fill_byte, right_bytes);
      }
    }
  } else {
    const cv::Scalar pad_scalar = cv::Scalar::all(fill_byte);
    if (out.pad_h > 0) canvas(cv::Rect(0, 0, side, out.pad_h)).setTo(pad_scalar);
    if (bottom_h > 0) canvas(cv::Rect(0, bottom_y, side, bottom_h)).setTo(pad_scalar);
    if (out.pad_w > 0) canvas(cv::Rect(0, out.pad_h, out.pad_w, new_h)).setTo(pad_scalar);
    if (right_w > 0) canvas(cv::Rect(right_x, out.pad_h, right_w, new_h)).setTo(pad_scalar);
  }

  out.padded = canvas;
  return out;
}

LetterboxResult Letterbox(const cv::Mat& image, int side, int color) {
  cv::Mat canvas;
  return LetterboxInto(image, canvas, side, color);
}

}  // namespace umeonigiri_vision
