// SPDX-License-Identifier: MIT
// Subscriptions are managed on the executor timer thread to avoid callback-group races.
#ifndef UMEONIGIRI_WEBNAV_VISION_LISTENER_HPP_
#define UMEONIGIRI_WEBNAV_VISION_LISTENER_HPP_

#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "umeonigiri_webnav/ports.hpp"
#include "umeonigiri_webnav/vision_cache.hpp"

namespace umeonigiri_webnav {

class VisionListener : public VisionSource {
 public:
  explicit VisionListener(rclcpp::Node::SharedPtr shared_node = nullptr);
  ~VisionListener() override;

  nlohmann::json Status() override;
  std::optional<VisionFrame> Latest(long after_seq, double timeout_s) override;
  void SetEnabled(bool enabled) override;
  bool IsEnabled() const override { return enabled_.load(std::memory_order_relaxed); }
  bool IsShuttingDown() const override {
    return shutting_down_.load(std::memory_order_relaxed);
  }
  void Shutdown() override;

 private:
  using Clock = std::chrono::steady_clock;

  void TouchDetectionsActivity() noexcept;
  void TouchImageActivity() noexcept;
  bool IsDetRecentlyActive() const noexcept;
  bool IsImageRecentlyActive() const noexcept;
  void ApplyEnabled();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
  rclcpp::TimerBase::SharedPtr reconcile_timer_;
  std::mutex timer_mutex_;
  std::atomic<bool> enabled_{true};
  std::atomic<bool> shutting_down_{false};
  std::atomic<bool> image_subscribed_atomic_{false};
  std::atomic<int64_t> last_det_access_ns_{0};
  std::atomic<int64_t> last_image_access_ns_{0};
  bool image_subscribed_ = false;
  bool det_subscribed_ = false;
  VisionCache cache_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_VISION_LISTENER_HPP_
