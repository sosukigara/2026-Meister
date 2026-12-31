// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/vision_listener.hpp"

#include <chrono>

namespace umeonigiri_webnav {
namespace {

constexpr char kNodeName[] = "umeonigiri_webnav_vision_listener";
constexpr char kImageTopic[] = "detection_image";
constexpr char kDetectionsTopic[] = "detections";
constexpr std::chrono::milliseconds kReconcilePeriod{40};
constexpr std::chrono::seconds kIdleSuspendTimeout{10};
constexpr double kColdStartFrameWaitSeconds = 0.8;

}  // namespace

VisionListener::VisionListener(rclcpp::Node::SharedPtr shared_node)
    : node_(shared_node ? std::move(shared_node)
                        : std::make_shared<rclcpp::Node>(kNodeName)) {
  // Stay suspended with timer canceled (0 Hz wakeups) until a Web UI client wakes it.
  ApplyEnabled();
  reconcile_timer_ = node_->create_wall_timer(kReconcilePeriod, [this] { ApplyEnabled(); });
  reconcile_timer_->cancel();
}

VisionListener::~VisionListener() { Shutdown(); }

void VisionListener::Shutdown() {
  {
    std::lock_guard<std::mutex> lock(timer_mutex_);
    shutting_down_.store(true, std::memory_order_release);
    if (reconcile_timer_) {
      reconcile_timer_->cancel();
    }
  }
  cache_.Shutdown();
}

void VisionListener::TouchDetectionsActivity() noexcept {
  if (shutting_down_.load(std::memory_order_acquire)) {
    return;
  }
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          Clock::now().time_since_epoch())
                          .count();
  last_det_access_ns_.store(now_ns, std::memory_order_relaxed);
  std::lock_guard<std::mutex> lock(timer_mutex_);
  if (shutting_down_.load(std::memory_order_acquire)) {
    return;
  }
  if (reconcile_timer_ && reconcile_timer_->is_canceled()) {
    reconcile_timer_->reset();
  }
}

void VisionListener::TouchImageActivity() noexcept {
  if (shutting_down_.load(std::memory_order_acquire)) {
    return;
  }
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          Clock::now().time_since_epoch())
                          .count();
  last_det_access_ns_.store(now_ns, std::memory_order_relaxed);
  last_image_access_ns_.store(now_ns, std::memory_order_relaxed);
  std::lock_guard<std::mutex> lock(timer_mutex_);
  if (shutting_down_.load(std::memory_order_acquire)) {
    return;
  }
  if (reconcile_timer_ && reconcile_timer_->is_canceled()) {
    reconcile_timer_->reset();
  }
}

bool VisionListener::IsDetRecentlyActive() const noexcept {
  const auto last_ns = last_det_access_ns_.load(std::memory_order_relaxed);
  if (last_ns <= 0) {
    return false;
  }
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          Clock::now().time_since_epoch())
                          .count();
  const auto timeout_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(kIdleSuspendTimeout).count();
  return (now_ns - last_ns) <= timeout_ns;
}

bool VisionListener::IsImageRecentlyActive() const noexcept {
  const auto last_ns = last_image_access_ns_.load(std::memory_order_relaxed);
  if (last_ns <= 0) {
    return false;
  }
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          Clock::now().time_since_epoch())
                          .count();
  const auto timeout_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(kIdleSuspendTimeout).count();
  return (now_ns - last_ns) <= timeout_ns;
}

void VisionListener::ApplyEnabled() {
  const bool enabled = enabled_.load(std::memory_order_relaxed);
  // Subscribe to /detection_image only when snapshot/MJPEG endpoints are actively accessed,
  // so polling GET /api/vision never pulls raw BGR frames over FastDDS.
  const bool want_det = enabled && IsDetRecentlyActive();
  const bool want_img = enabled && IsImageRecentlyActive();
  bool changed = false;

  if (want_det != det_subscribed_) {
    if (want_det) {
      const rclcpp::QoS detection_qos = rclcpp::SensorDataQoS();
      detections_sub_ = node_->create_subscription<vision_msgs::msg::Detection2DArray>(
          kDetectionsTopic, detection_qos,
          [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
            cache_.SetDetections(*msg);
          });
    } else {
      detections_sub_.reset();
    }
    det_subscribed_ = want_det;
    changed = true;
  }

  if (want_img != image_subscribed_) {
    if (want_img) {
      // SensorDataQoS (best_effort, depth 1): reliable QoS on raw images stalls publisher ACKs.
      const rclcpp::QoS image_qos = rclcpp::SensorDataQoS();
      image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
          kImageTopic, image_qos,
          [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            cache_.SetFrame(std::move(msg));
          });
    } else {
      image_sub_.reset();
    }
    image_subscribed_ = want_img;
    image_subscribed_atomic_.store(want_img, std::memory_order_release);
    changed = true;
  }

  if (!det_subscribed_ && !image_subscribed_) {
    std::lock_guard<std::mutex> lock(timer_mutex_);
    if (reconcile_timer_ && !reconcile_timer_->is_canceled()) {
      reconcile_timer_->cancel();
    }
  }
  if (changed) {
    RCLCPP_INFO(node_->get_logger(), "Vision monitor subscriptions: det=%s img=%s (enabled=%d)",
                det_subscribed_ ? "ACTIVE" : "SUSPENDED",
                image_subscribed_ ? "ACTIVE" : "SUSPENDED",
                static_cast<int>(enabled));
  }
}

nlohmann::json VisionListener::Status() {
  TouchDetectionsActivity();
  nlohmann::json payload = cache_.Status();
  payload["monitor"] = enabled_.load(std::memory_order_relaxed);
  // Include publisher counts so UI can distinguish monitor-off from missing publishers.
  payload["publishers"] = {{"detection_image", node_->count_publishers(kImageTopic)},
                           {"detections", node_->count_publishers(kDetectionsTopic)}};
  return payload;
}

std::optional<VisionFrame> VisionListener::Latest(long after_seq, double timeout_s) {
  TouchImageActivity();
  if (timeout_s <= 0.0 && enabled_.load(std::memory_order_relaxed) &&
      !image_subscribed_atomic_.load(std::memory_order_acquire) &&
      node_->count_publishers(kImageTopic) > 0) {
    return cache_.Latest(after_seq, kColdStartFrameWaitSeconds);
  }
  return cache_.Latest(after_seq, timeout_s);
}

void VisionListener::SetEnabled(bool enabled) {
  if (enabled) {
    TouchDetectionsActivity();
  } else {
    last_det_access_ns_.store(0, std::memory_order_relaxed);
    last_image_access_ns_.store(0, std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(timer_mutex_);
    if (!shutting_down_.load(std::memory_order_acquire) &&
        reconcile_timer_ && reconcile_timer_->is_canceled()) {
      reconcile_timer_->reset();
    }
  }
  enabled_.store(enabled, std::memory_order_relaxed);
  if (!enabled) {
    cache_.NotifyAll();
  }
}

}  // namespace umeonigiri_webnav
