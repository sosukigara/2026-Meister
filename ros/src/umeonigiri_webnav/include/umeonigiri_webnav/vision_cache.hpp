// SPDX-License-Identifier: MIT
// Caches raw Image messages zero-copy and lazily converts BGR + encodes JPEG only on Latest().
#ifndef UMEONIGIRI_WEBNAV_VISION_CACHE_HPP_
#define UMEONIGIRI_WEBNAV_VISION_CACHE_HPP_

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

struct VisionDetection {
  std::string label;
  double score;
  double x;
  double y;
  double width;
  double height;
};

inline constexpr int kStaleAfterMs = 2500;

class VisionCache {
 public:
  explicit VisionCache(int stale_after_ms = kStaleAfterMs);

  // Zero-copy hot path for ROS subscriptions: stores pointer only, defers cvtColor + JPEG to Latest().
  bool SetFrame(sensor_msgs::msg::Image::ConstSharedPtr msg);

  // Compatibility overload for tests/callers holding a reference.
  bool SetFrame(const sensor_msgs::msg::Image& msg);

  void SetDetections(const vision_msgs::msg::Detection2DArray& msg);

  nlohmann::json Status() const;

  std::optional<VisionFrame> Latest(long after_seq, double timeout_s);

  void NotifyAll();
  void Shutdown();

 private:
  using Clock = std::chrono::steady_clock;

  // Lock ordering: acquire encode_mutex_ before mutex_ to deduplicate JPEG encodes
  // without stalling SetFrame() or Status().
  std::mutex encode_mutex_;
  cv::Mat bgr_buf_;
  std::vector<unsigned char> encode_buf_;
  mutable std::mutex mutex_;
  std::condition_variable frame_cv_;
  bool shutting_down_ = false;

  bool has_frame_ = false;
  long seq_ = 0;
  sensor_msgs::msg::Image::ConstSharedPtr latest_msg_;
  long jpeg_seq_ = -1;
  std::string jpeg_;
  int width_ = 0;
  int height_ = 0;
  std::string frame_id_;
  Clock::time_point frame_at_{};
  std::deque<Clock::time_point> arrivals_;

  bool has_detections_ = false;
  std::size_t detection_count_ = 0;
  Clock::time_point detections_at_{};
  std::vector<VisionDetection> detections_;
  const int stale_after_ms_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_VISION_CACHE_HPP_
