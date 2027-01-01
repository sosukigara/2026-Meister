// SPDX-License-Identifier: MIT
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/bounding_box2_d.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/object_hypothesis.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>

#include "umeonigiri_vision/draw.hpp"
#include "umeonigiri_vision/image_util.hpp"
#include "umeonigiri_vision/target_selector.hpp"
#include "umeonigiri_vision/yolo_detector.hpp"

namespace umeonigiri_vision {
namespace {

constexpr char kNodeName[] = "umeonigiri_vision";

vision_msgs::msg::Detection2D ToDetection2D(
    const std_msgs::msg::Header& header, const Detection& det) {
  vision_msgs::msg::Detection2D d2d;
  d2d.header = header;
  d2d.id = det.class_name;

  vision_msgs::msg::ObjectHypothesisWithPose hyp;
  hyp.hypothesis.class_id = std::to_string(det.class_id);
  hyp.hypothesis.score = det.confidence;
  d2d.results.push_back(hyp);

  d2d.bbox.center.position.x = (det.x1 + det.x2) / 2.0;
  d2d.bbox.center.position.y = (det.y1 + det.y2) / 2.0;
  d2d.bbox.size_x = det.x2 - det.x1;
  d2d.bbox.size_y = det.y2 - det.y1;
  return d2d;
}

std::unique_ptr<vision_msgs::msg::Detection2DArray> BuildDetectionArray(
    const sensor_msgs::msg::Image& msg, const std::vector<Detection>& dets) {
  auto array = std::make_unique<vision_msgs::msg::Detection2DArray>();
  array->header = msg.header;
  array->detections.reserve(dets.size());
  for (const Detection& det : dets) {
    array->detections.push_back(ToDetection2D(msg.header, det));
  }
  return array;
}

class DetectionNode final : public rclcpp::Node {
 public:
  DetectionNode()
      : rclcpp::Node(kNodeName,
                     rclcpp::NodeOptions().use_intra_process_comms(true)),
        publish_annotated_(declare_parameter<bool>("publish_annotated", true)) {
    const std::string image_topic =
        declare_parameter<std::string>("image_topic", "image_raw");
    const int raw_coord_w = static_cast<int>(declare_parameter<int>("coord_width", 0));
    const int raw_coord_h = static_cast<int>(declare_parameter<int>("coord_height", 0));
    coord_width_ = raw_coord_w > 0 ? raw_coord_w : 0;
    coord_height_ = raw_coord_h > 0 ? raw_coord_h : 0;
    const double raw_rate = declare_parameter<double>("rate", 10.0);
    const double rate = (std::isfinite(raw_rate) && raw_rate > 0.0)
                            ? std::max(0.1, raw_rate)
                            : 10.0;
    const int inference_threads = static_cast<int>(
        std::max<int64_t>(1, declare_parameter<int>("inference_threads", 4)));
    const double raw_conf = declare_parameter<double>("conf_threshold", 0.25);
    const float conf_threshold = static_cast<float>(
        std::isfinite(raw_conf) ? std::clamp(raw_conf, 0.0, 1.0) : 0.25);
    const double raw_iou = declare_parameter<double>("iou_threshold", 0.45);
    const float iou_threshold = static_cast<float>(
        std::isfinite(raw_iou) ? std::clamp(raw_iou, 0.0, 1.0) : 0.45);
    const double raw_lock_radius =
        declare_parameter<double>("target_lock_radius", 120.0);
    TargetSelectorOptions selector_options;
    selector_options.target_class = declare_parameter<int>("target_class", -1);
    selector_options.min_confidence = conf_threshold;
    selector_options.lock_radius_px = static_cast<float>(
        std::isfinite(raw_lock_radius) ? std::max(0.0, raw_lock_radius) : 120.0);
    selector_options.lock_grace_frames = static_cast<int>(
        std::max<int64_t>(1, declare_parameter<int>("lock_grace_frames", 3)));
    selector_options.alpha_pos =
        static_cast<float>(declare_parameter<double>("target_alpha_pos", 0.70));
    selector_options.beta_vel =
        static_cast<float>(declare_parameter<double>("target_beta_vel", 0.25));
    target_selector_ = std::make_unique<TargetSelector>(selector_options);

    detector_ = std::make_unique<YoloDetector>(
        declare_parameter<std::string>("model_path", ""), conf_threshold,
        iou_threshold, inference_threads);

    RCLCPP_INFO(get_logger(), "モデルを読み込みました: %s",
                detector_->model_path().c_str());
    RCLCPP_INFO(get_logger(), "画像トピック '%s' を購読開始 (%.2f Hz, %d スレッド)",
                image_topic.c_str(), rate, inference_threads);

    pub_detections_ =
        create_publisher<vision_msgs::msg::Detection2DArray>("detections", 10);
    pub_annotated_ =
        create_publisher<sensor_msgs::msg::Image>("detection_image", 10);
    // depth=1 drops stale targets for arm control.
    pub_target_ = create_publisher<vision_msgs::msg::Detection2DArray>(
        "target", rclcpp::QoS(rclcpp::KeepLast(1)));

    // depth=1 best-effort volatile QoS keeps only the latest frame.
    auto image_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    image_qos.best_effort();
    image_qos.durability_volatile();
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic, image_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          OnImage(std::move(msg));
        });

    // Decouple inference onto a dedicated worker thread; wall timers drift by callback execution time.
    worker_ = std::thread([this, rate]() { WorkerLoop(rate); });
  }

  ~DetectionNode() override {
    {
      std::lock_guard<std::mutex> lock(frame_mutex_);
      running_ = false;
    }
    frame_cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

 private:
  bool AnyoneListening() const {
    if (pub_detections_->get_subscription_count() > 0 ||
        pub_target_->get_subscription_count() > 0) {
      return true;
    }
    return publish_annotated_ &&
           pub_annotated_->get_subscription_count() > 0;
  }

  void OnImage(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    {
      std::lock_guard<std::mutex> lock(frame_mutex_);
      latest_frame_ = std::move(msg);
      has_new_frame_ = true;
    }
    frame_cv_.notify_one();
  }

  void WorkerLoop(double rate) {
    const auto period = std::chrono::duration_cast<
        std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / rate));
    auto next_allowed = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(frame_mutex_);
    while (running_) {
      // Event-driven wakeup with rate cap avoids beat-frequency frame drops (e.g. 30Hz vs 30Hz -> 15Hz).
      frame_cv_.wait(lock, [this]() { return !running_ || has_new_frame_; });
      if (!running_) {
        break;
      }
      if (std::chrono::steady_clock::now() < next_allowed) {
        frame_cv_.wait_until(lock, next_allowed, [this]() { return !running_; });
        if (!running_ || !has_new_frame_) {
          continue;
        }
      }
      sensor_msgs::msg::Image::ConstSharedPtr msg = latest_frame_;
      has_new_frame_ = false;
      lock.unlock();
      next_allowed = std::chrono::steady_clock::now() + period;
      if (rclcpp::ok() && AnyoneListening()) {
        ProcessFrame(*msg);
      }
      lock.lock();
    }
  }

  void ProcessFrame(const sensor_msgs::msg::Image& msg) {
    ++process_count_;
    std::vector<Detection> detections;
    cv::Mat bgr;
    try {
      // Zero-copy view for bgr8 avoids 921 KB clone.
      bgr = BgrViewOrConvertFromImageMsg(msg);
      detections = detector_->Detect(bgr);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "検出処理に失敗しました: %s", e.what());
      return;
    }

    if (!rclcpp::ok()) {
      return;
    }
    pub_detections_->publish(BuildDetectionArray(msg, ScaleDetections(detections, msg)));
    PublishTarget(msg, detections);

    // Skip annotation/conversion (921 KB) when no image subscribers exist.
    if (publish_annotated_ && pub_annotated_->get_subscription_count() > 0) {
      try {
        // Use ImageMsgFromBgr instead of cv_bridge::cv2_to_imgmsg (avoids runtime KeyError in some envs).
        auto annotated_msg = std::make_unique<sensor_msgs::msg::Image>(
            ImageMsgFromBgr(DrawDetections(bgr, detections)));
        annotated_msg->header = msg.header;
        pub_annotated_->publish(std::move(annotated_msg));
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "描画画像の生成・配信に失敗しました: %s", e.what());
      }
    }

    RCLCPP_DEBUG(get_logger(), "[%zu] %zu 件検出", process_count_,
                 detections.size());
  }

  std::vector<Detection> ScaleDetections(const std::vector<Detection>& dets,
                                         const sensor_msgs::msg::Image& msg) const {
    if (coord_width_ <= 0 || coord_height_ <= 0 || msg.width == 0 || msg.height == 0) {
      return dets;
    }
    if (static_cast<int>(msg.width) == coord_width_ &&
        static_cast<int>(msg.height) == coord_height_) {
      return dets;
    }
    const float sx = static_cast<float>(coord_width_) / static_cast<float>(msg.width);
    const float sy = static_cast<float>(coord_height_) / static_cast<float>(msg.height);
    std::vector<Detection> out = dets;
    for (auto& d : out) {
      d.x1 *= sx;
      d.x2 *= sx;
      d.y1 *= sy;
      d.y2 *= sy;
    }
    return out;
  }

  void PublishTarget(const sensor_msgs::msg::Image& msg,
                     const std::vector<Detection>& detections) {
    const Target target = target_selector_->Select(
        detections, static_cast<int>(msg.width),
        static_cast<int>(msg.height));
    auto out = std::make_unique<vision_msgs::msg::Detection2DArray>();
    out->header = msg.header;
    if (target.valid) {
      Detection scaled = target.detection;
      if (coord_width_ > 0 && coord_height_ > 0 && msg.width > 0 && msg.height > 0 &&
          (static_cast<int>(msg.width) != coord_width_ ||
           static_cast<int>(msg.height) != coord_height_)) {
        const float sx = static_cast<float>(coord_width_) / static_cast<float>(msg.width);
        const float sy = static_cast<float>(coord_height_) / static_cast<float>(msg.height);
        scaled.x1 *= sx;
        scaled.x2 *= sx;
        scaled.y1 *= sy;
        scaled.y2 *= sy;
      }
      out->detections.push_back(ToDetection2D(msg.header, scaled));
    }
    pub_target_->publish(std::move(out));

    RCLCPP_DEBUG(get_logger(),
                 "target valid=%d locked=%d offset=(%.3f, %.3f)", target.valid,
                 target.locked, target.offset_x, target.offset_y);
  }

  bool publish_annotated_;
  int coord_width_{0};
  int coord_height_{0};
  std::mutex frame_mutex_;
  std::condition_variable frame_cv_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_frame_;
  bool has_new_frame_ = false;
  std::size_t process_count_ = 0;
  std::unique_ptr<YoloDetector> detector_;
  std::unique_ptr<TargetSelector> target_selector_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_detections_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_annotated_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_target_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  std::thread worker_;
  std::atomic<bool> running_{true};
};

}  // namespace
}  // namespace umeonigiri_vision

int main(int argc, char** argv) {
  // Catch init exceptions to log reason and exit 1 instead of SIGABRT (134).
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<umeonigiri_vision::DetectionNode>());
    rclcpp::shutdown();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    rclcpp::shutdown();
    rc = 1;
  }
  return rc;
}
