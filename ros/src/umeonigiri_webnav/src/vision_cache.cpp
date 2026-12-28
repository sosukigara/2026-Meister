// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/vision_cache.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <utility>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace umeonigiri_webnav {
namespace {

constexpr double kFpsWindowSeconds = 2.0;
constexpr std::size_t kMaxArrivalSamples = 256;
constexpr std::size_t kMaxDetections = 12;
// WebUI panels display the stream at ~416 CSS px width; encoding 640px frames at
// quality 65 exceeded the ~1 MB/s Orange Pi WiFi link and caused MJPEG backpressure.
constexpr int kJpegQuality = 45;
constexpr int kMaxEncodeWidth = 480;

int ChannelsOf(const std::string& encoding) {
  if (encoding == "mono8") {
    return 1;
  }
  if (encoding == "bgr8" || encoding == "rgb8") {
    return 3;
  }
  if (encoding == "bgra8" || encoding == "rgba8") {
    return 4;
  }
  return 0;
}

bool ValidateImageMsg(const sensor_msgs::msg::Image& msg) {
  const int channels = ChannelsOf(msg.encoding);
  if (channels == 0 || msg.width == 0 || msg.height == 0 ||
      msg.width > 16384U || msg.height > 16384U) {
    return false;
  }
  const std::uint64_t min_step =
      static_cast<std::uint64_t>(msg.width) * static_cast<std::uint64_t>(channels);
  const std::uint64_t min_bytes =
      static_cast<std::uint64_t>(msg.step) * static_cast<std::uint64_t>(msg.height);
  if (static_cast<std::uint64_t>(msg.step) < min_step ||
      static_cast<std::uint64_t>(msg.data.size()) < min_bytes) {
    return false;
  }
  return true;
}

// Convert to BGR only inside Latest() right before JPEG encode (zero-copy view for bgr8).
bool ToBgrForEncode(const sensor_msgs::msg::Image& msg, cv::Mat& bgr) {
  const int channels = ChannelsOf(msg.encoding);
  if (channels == 0 || msg.width == 0 || msg.height == 0) {
    return false;
  }
  const int type = channels == 1 ? CV_8UC1 : (channels == 3 ? CV_8UC3 : CV_8UC4);
  const cv::Mat view(static_cast<int>(msg.height), static_cast<int>(msg.width), type,
                     const_cast<unsigned char*>(msg.data.data()), msg.step);
  if (msg.encoding == "bgr8") {
    bgr = view;
  } else if (msg.encoding == "rgb8") {
    cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
  } else if (msg.encoding == "bgra8") {
    cv::cvtColor(view, bgr, cv::COLOR_BGRA2BGR);
  } else if (msg.encoding == "rgba8") {
    cv::cvtColor(view, bgr, cv::COLOR_RGBA2BGR);
  } else {
    cv::cvtColor(view, bgr, cv::COLOR_GRAY2BGR);
  }
  return true;
}

double Round(double value, int digits) {
  static constexpr double kPow10[] = {1.0, 10.0, 100.0, 1000.0, 10000.0};
  const double scale =
      (digits >= 0 && digits < 5) ? kPow10[digits] : std::pow(10.0, digits);
  return std::round(value * scale) / scale;
}

int AgeMs(const std::chrono::steady_clock::time_point& now,
          const std::chrono::steady_clock::time_point& then) {
  const auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - then).count();
  return elapsed > 0 ? static_cast<int>(elapsed) : 0;
}

}  // namespace

VisionCache::VisionCache(int stale_after_ms) : stale_after_ms_(stale_after_ms) {}

bool VisionCache::SetFrame(sensor_msgs::msg::Image::ConstSharedPtr msg) {
  if (!msg || !ValidateImageMsg(*msg)) {
    return false;
  }
  const Clock::time_point now = Clock::now();

  std::lock_guard<std::mutex> lock(mutex_);
  if (shutting_down_) {
    return false;
  }
  width_ = static_cast<int>(msg->width);
  height_ = static_cast<int>(msg->height);
  frame_id_ = msg->header.frame_id;
  latest_msg_ = std::move(msg);
  frame_at_ = now;
  has_frame_ = true;
  ++seq_;
  arrivals_.push_back(now);
  const Clock::time_point cutoff =
      now - std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(kFpsWindowSeconds));
  while (arrivals_.size() > 1 &&
         (arrivals_.front() < cutoff || arrivals_.size() > kMaxArrivalSamples)) {
    arrivals_.pop_front();
  }
  frame_cv_.notify_all();
  return true;
}

bool VisionCache::SetFrame(const sensor_msgs::msg::Image& msg) {
  if (!ValidateImageMsg(msg)) {
    return false;
  }
  return SetFrame(std::make_shared<sensor_msgs::msg::Image>(msg));
}

void VisionCache::SetDetections(const vision_msgs::msg::Detection2DArray& msg) {
  std::vector<VisionDetection> parsed;
  parsed.reserve(msg.detections.size());
  for (const vision_msgs::msg::Detection2D& detection : msg.detections) {
    VisionDetection entry;
    entry.label = detection.id.empty() ? "unknown" : detection.id;
    const double raw_score =
        detection.results.empty() ? 0.0 : detection.results.front().hypothesis.score;
    entry.score = std::isfinite(raw_score) ? raw_score : 0.0;
    entry.x = std::isfinite(detection.bbox.center.position.x)
                  ? detection.bbox.center.position.x
                  : 0.0;
    entry.y = std::isfinite(detection.bbox.center.position.y)
                  ? detection.bbox.center.position.y
                  : 0.0;
    entry.width = std::isfinite(detection.bbox.size_x) ? detection.bbox.size_x : 0.0;
    entry.height = std::isfinite(detection.bbox.size_y) ? detection.bbox.size_y : 0.0;
    parsed.push_back(std::move(entry));
  }
  const std::size_t raw_count = parsed.size();
  const std::size_t keep = std::min(parsed.size(), kMaxDetections);
  std::partial_sort(parsed.begin(), parsed.begin() + static_cast<std::ptrdiff_t>(keep),
                    parsed.end(),
                    [](const VisionDetection& a, const VisionDetection& b) {
                      return a.score > b.score;
                    });
  if (parsed.size() > keep) {
    parsed.resize(keep);
  }

  std::lock_guard<std::mutex> lock(mutex_);
  detections_ = std::move(parsed);
  detection_count_ = raw_count;
  detections_at_ = Clock::now();
  has_detections_ = true;
}

nlohmann::json VisionCache::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const Clock::time_point now = Clock::now();

  double fps = 0.0;
  if (arrivals_.size() >= 2) {
    const double span =
        std::chrono::duration<double>(arrivals_.back() - arrivals_.front()).count();
    if (span > 0.0) {
      fps = static_cast<double>(arrivals_.size() - 1) / span;
    }
  }

  nlohmann::json payload;
  payload["has_frame"] = has_frame_;
  payload["seq"] = seq_;
  payload["fps"] = Round(fps, 1);
  payload["stale"] = has_frame_ && AgeMs(now, frame_at_) > stale_after_ms_;
  payload["frame_age_ms"] = has_frame_ ? nlohmann::json(AgeMs(now, frame_at_))
                                       : nlohmann::json(nullptr);
  payload["width"] = has_frame_ ? nlohmann::json(width_) : nlohmann::json(nullptr);
  payload["height"] = has_frame_ ? nlohmann::json(height_) : nlohmann::json(nullptr);
  payload["frame_id"] = has_frame_ ? nlohmann::json(frame_id_) : nlohmann::json(nullptr);
  payload["stale_after_ms"] = stale_after_ms_;
  payload["detection_count"] = detection_count_;
  payload["detection_age_ms"] =
      has_detections_ ? nlohmann::json(AgeMs(now, detections_at_)) : nlohmann::json(nullptr);

  nlohmann::json list = nlohmann::json::array();
  for (const VisionDetection& detection : detections_) {
    // x/y are the bbox center (vision_msgs bbox.center); cx/cy are the explicit
    // center marker and w/h alias width/height for the debug overlay contract.
    const double x = Round(detection.x, 1);
    const double y = Round(detection.y, 1);
    const double width = Round(detection.width, 1);
    const double height = Round(detection.height, 1);
    list.push_back(nlohmann::json{{"label", detection.label},
                                  {"score", Round(detection.score, 3)},
                                  {"x", x},
                                  {"y", y},
                                  {"width", width},
                                  {"height", height},
                                  {"w", width},
                                  {"h", height},
                                  {"cx", x},
                                  {"cy", y}});
  }
  payload["detections"] = std::move(list);
  return payload;
}

std::optional<VisionFrame> VisionCache::Latest(long after_seq, double timeout_s) {
  const auto ready = [this, after_seq] {
    return shutting_down_ || (has_frame_ && seq_ > after_seq);
  };
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!ready() && timeout_s > 0.0) {
      frame_cv_.wait_for(lock, std::chrono::duration<double>(timeout_s), ready);
    }
    if (shutting_down_ || !(has_frame_ && seq_ > after_seq)) {
      return std::nullopt;
    }
    if (jpeg_seq_ == seq_) {
      return VisionFrame{seq_, jpeg_};
    }
  }

  // Serialize JPEG encoding across concurrent stream clients while keeping SetFrame() lock-free of encoding.
  std::lock_guard<std::mutex> encode_lock(encode_mutex_);
  sensor_msgs::msg::Image::ConstSharedPtr msg_to_encode;
  long target_seq = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_ || !(has_frame_ && seq_ > after_seq)) {
      return std::nullopt;
    }
    if (jpeg_seq_ == seq_) {
      return VisionFrame{seq_, jpeg_};
    }
    msg_to_encode = latest_msg_;
    target_seq = seq_;
  }

  if (!msg_to_encode) {
    return std::nullopt;
  }
  if (!ToBgrForEncode(*msg_to_encode, bgr_buf_)) {
    return std::nullopt;
  }

  encode_buf_.clear();
  static const std::vector<int> kEncodeParams = {cv::IMWRITE_JPEG_QUALITY, kJpegQuality};
  cv::Mat encode_mat;
  if (bgr_buf_.cols > kMaxEncodeWidth) {
    const double scale = static_cast<double>(kMaxEncodeWidth) /
                         static_cast<double>(bgr_buf_.cols);
    const int out_h = std::max(1, static_cast<int>(std::lround(bgr_buf_.rows * scale)));
    cv::resize(bgr_buf_, encode_mat, cv::Size(kMaxEncodeWidth, out_h), 0.0, 0.0,
               cv::INTER_AREA);
  }
  if (!cv::imencode(".jpg", encode_mat.empty() ? bgr_buf_ : encode_mat, encode_buf_,
                    kEncodeParams)) {
    return std::nullopt;
  }
  std::string jpeg(reinterpret_cast<const char*>(encode_buf_.data()), encode_buf_.size());

  std::lock_guard<std::mutex> lock(mutex_);
  if (shutting_down_) {
    return std::nullopt;
  }
  if (seq_ == target_seq) {
    jpeg_ = jpeg;
    jpeg_seq_ = target_seq;
  }
  return VisionFrame{target_seq, std::move(jpeg)};
}

void VisionCache::NotifyAll() {
  std::lock_guard<std::mutex> lock(mutex_);
  frame_cv_.notify_all();
}

void VisionCache::Shutdown() {
  std::lock_guard<std::mutex> lock(mutex_);
  shutting_down_ = true;
  frame_cv_.notify_all();
}

}  // namespace umeonigiri_webnav
