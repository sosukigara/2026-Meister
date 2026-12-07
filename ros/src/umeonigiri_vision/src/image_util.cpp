// SPDX-License-Identifier: MIT
#include "umeonigiri_vision/image_util.hpp"

#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

#include <opencv2/imgproc.hpp>

namespace umeonigiri_vision {
namespace {

// Validate step and buffer size before constructing a cv::Mat view.
void RequireLayout(const sensor_msgs::msg::Image& msg, size_t bytes_per_pixel) {
  if (msg.width == 0 || msg.height == 0) {
    throw ImageConversionError("画像が壊れています: 幅か高さが 0 です");
  }
  const uint32_t max_dim = static_cast<uint32_t>(std::numeric_limits<int>::max());
  if (msg.width > max_dim || msg.height > max_dim) {
    throw ImageConversionError("画像が壊れています: 幅または高さが上限を超えています");
  }
  const uint64_t min_step =
      static_cast<uint64_t>(msg.width) * static_cast<uint64_t>(bytes_per_pixel);
  if (static_cast<uint64_t>(msg.step) < min_step) {
    throw ImageConversionError(
        "画像が壊れています: step=" + std::to_string(msg.step) + " が幅 " +
        std::to_string(msg.width) + " x " + std::to_string(bytes_per_pixel) +
        " = " + std::to_string(min_step) + " に足りない");
  }
  const uint64_t required_bytes =
      static_cast<uint64_t>(msg.step) * static_cast<uint64_t>(msg.height);
  if (static_cast<uint64_t>(msg.data.size()) < required_bytes) {
    throw ImageConversionError(
        "画像が壊れています: data が step x height に足りない (data=" +
        std::to_string(msg.data.size()) + ", 必要 " +
        std::to_string(required_bytes) + ")");
  }
}

cv::Mat Decode16UC1BigEndian(const sensor_msgs::msg::Image& msg) {
  cv::Mat out(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_16UC1);
  for (uint32_t r = 0; r < msg.height; ++r) {
    const uint8_t* src = msg.data.data() + static_cast<size_t>(r) * msg.step;
    uint16_t* dst = out.ptr<uint16_t>(static_cast<int>(r));
    for (uint32_t c = 0; c < msg.width; ++c) {
      const size_t off = static_cast<size_t>(c) * 2U;
      dst[c] = static_cast<uint16_t>((static_cast<uint16_t>(src[off]) << 8) |
                                     static_cast<uint16_t>(src[off + 1U]));
    }
  }
  return out;
}

cv::Mat Decode32FC1BigEndian(const sensor_msgs::msg::Image& msg) {
  cv::Mat out(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_32FC1);
  for (uint32_t r = 0; r < msg.height; ++r) {
    const uint8_t* src = msg.data.data() + static_cast<size_t>(r) * msg.step;
    float* dst = out.ptr<float>(static_cast<int>(r));
    for (uint32_t c = 0; c < msg.width; ++c) {
      const size_t off = static_cast<size_t>(c) * 4U;
      const uint32_t bits =
          (static_cast<uint32_t>(src[off]) << 24) |
          (static_cast<uint32_t>(src[off + 1U]) << 16) |
          (static_cast<uint32_t>(src[off + 2U]) << 8) |
          static_cast<uint32_t>(src[off + 3U]);
      float val = 0.0f;
      std::memcpy(&val, &bits, sizeof(float));
      dst[c] = val;
    }
  }
  return out;
}

}  // namespace

cv::Mat BgrViewOrConvertFromImageMsg(const sensor_msgs::msg::Image& msg) {
  if (msg.encoding == "bgr8") {
    RequireLayout(msg, 3);
    void* const raw = const_cast<uint8_t*>(msg.data.data());
    return cv::Mat(static_cast<int>(msg.height),
                   static_cast<int>(msg.width),
                   CV_8UC3, raw, msg.step);
  }
  return BgrFromImageMsg(msg);
}

cv::Mat BgrFromImageMsg(const sensor_msgs::msg::Image& msg) {
  const std::string& enc = msg.encoding;
  const size_t w = msg.width;
  const int rows = static_cast<int>(msg.height);
  const int cols = static_cast<int>(w);
  void* const raw = const_cast<uint8_t*>(msg.data.data());
  const size_t step = msg.step;

  if (enc == "bgr8") {
    RequireLayout(msg, 3);
    return cv::Mat(rows, cols, CV_8UC3, raw, step).clone();
  }
  if (enc == "rgb8") {
    RequireLayout(msg, 3);
    cv::Mat src(rows, cols, CV_8UC3, raw, step);
    cv::Mat bgr;
    cv::cvtColor(src, bgr, cv::COLOR_RGB2BGR);
    return bgr;
  }
  if (enc == "rgba8" || enc == "bgra8") {
    RequireLayout(msg, 4);
    cv::Mat src(rows, cols, CV_8UC4, raw, step);
    cv::Mat bgr;
    cv::cvtColor(src, bgr,
                 enc == "rgba8" ? cv::COLOR_RGBA2BGR : cv::COLOR_BGRA2BGR);
    return bgr;
  }
  if (enc == "mono8" || enc == "8UC1") {
    RequireLayout(msg, 1);
    cv::Mat src(rows, cols, CV_8UC1, raw, step);
    cv::Mat bgr;
    cv::cvtColor(src, bgr, cv::COLOR_GRAY2BGR);
    return bgr;
  }
  if (enc == "yuv422_yuy2") {
    RequireLayout(msg, 2);
    if (msg.width % 2U != 0U) {
      throw ImageConversionError(
          "yuv422_yuy2 は幅が 2 の倍数である必要があります (width=" +
          std::to_string(msg.width) + ")");
    }
    cv::Mat src(rows, cols, CV_8UC2, raw, step);
    cv::Mat bgr;
    cv::cvtColor(src, bgr, cv::COLOR_YUV2BGR_YUY2);
    return bgr;
  }
  if (enc == "16UC1") {
    RequireLayout(msg, 2);
    if (msg.is_bigendian != 0) {
      return Decode16UC1BigEndian(msg);
    }
    return cv::Mat(rows, cols, CV_16UC1,
                   reinterpret_cast<uint16_t*>(raw), step)
        .clone();
  }
  if (enc == "32FC1") {
    RequireLayout(msg, 4);
    if (msg.is_bigendian != 0) {
      return Decode32FC1BigEndian(msg);
    }
    return cv::Mat(rows, cols, CV_32FC1,
                   reinterpret_cast<float*>(raw), step)
        .clone();
  }
  // Reject unknown encodings instead of guessing channel layout.
  throw ImageConversionError("未対応のエンコーディング: " + enc);
}

sensor_msgs::msg::Image ImageMsgFromBgr(const cv::Mat& bgr) {
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    throw ImageConversionError("bgr8 で書き出せるのは CV_8UC3 だけです");
  }

  sensor_msgs::msg::Image msg;
  msg.height = static_cast<uint32_t>(bgr.rows);
  msg.width = static_cast<uint32_t>(bgr.cols);
  msg.encoding = "bgr8";
  msg.is_bigendian = 0;
  const uint64_t row_bytes_64 = static_cast<uint64_t>(bgr.cols) * 3U;
  if (row_bytes_64 > std::numeric_limits<uint32_t>::max()) {
    throw ImageConversionError("画像の行バイト数が uint32_t 上限を超えています");
  }
  const uint32_t row_bytes = static_cast<uint32_t>(row_bytes_64);
  msg.step = row_bytes;
  const size_t total = static_cast<size_t>(row_bytes) * bgr.rows;

  // Copy directly if contiguous to avoid intermediate buffer.
  if (bgr.isContinuous()) {
    msg.data.assign(bgr.ptr<uint8_t>(), bgr.ptr<uint8_t>() + total);
  } else {
    msg.data.resize(total);
    for (int r = 0; r < bgr.rows; ++r) {
      std::memcpy(msg.data.data() + static_cast<size_t>(r) * row_bytes,
                  bgr.ptr<uint8_t>(r), row_bytes);
    }
  }
  return msg;
}

}  // namespace umeonigiri_vision
