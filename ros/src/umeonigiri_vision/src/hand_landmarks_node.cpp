// SPDX-License-Identifier: MIT
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "umeonigiri_vision/hand_landmark_detector.hpp"
#include "umeonigiri_vision/image_util.hpp"

namespace umeonigiri_vision {
namespace {

constexpr char kNodeName[] = "umeonigiri_hand_landmarks";

geometry_msgs::msg::PoseArray BuildPoseArray(
    const sensor_msgs::msg::Image& msg,
    const std::optional<HandLandmarks>& result) {
  // Empty poses signals no hand; identity quaternion avoids invalid zero-norm orientation.
  geometry_msgs::msg::PoseArray array;
  array.header = msg.header;
  if (!result.has_value()) {
    return array;
  }
  array.poses.reserve(result->landmarks.size());
  for (const cv::Point2f& p : result->landmarks) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x;
    pose.position.y = p.y;
    pose.position.z = 0.0;
    pose.orientation.w = 1.0;
    array.poses.push_back(pose);
  }
  return array;
}

class HandLandmarksNode final : public rclcpp::Node {
 public:
  HandLandmarksNode()
      : rclcpp::Node(kNodeName),
        min_interval_(MinInterval(*this)),
        hand_timeout_(SanitizeTimeout(declare_parameter<double>("hand_timeout_sec", 0.5))) {
    const std::string image_topic =
        declare_parameter<std::string>("image_topic", "/camera/image_raw");
    const double raw_score = declare_parameter<double>("score_threshold", 0.2);
    const float score_threshold = static_cast<float>(
        std::isfinite(raw_score) ? std::clamp(raw_score, 0.0, 1.0) : 0.2);
    detector_ = std::make_unique<HandLandmarkDetector>(
        declare_parameter<std::string>("model_path", ""),
        score_threshold,
        kHandDefaultNumLandmarks,
        static_cast<int>(std::max<int64_t>(
            1, declare_parameter<int>("inference_threads", 2))));

    RCLCPP_INFO(get_logger(), "手 keypoint モデルを読み込みました: %s",
                detector_->model_path().c_str());
    RCLCPP_INFO(get_logger(),
                "画像トピック '%s' を購読開始 (最大 %.2f Hz, 手なし猶予 %.3f 秒)",
                image_topic.c_str(), min_interval_ > 0.0 ? 1.0 / min_interval_ : 0.0,
                hand_timeout_);

    pub_ = create_publisher<geometry_msgs::msg::PoseArray>("hand_landmarks", 10);
    auto image_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    image_qos.best_effort();
    image_qos.durability_volatile();
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic, image_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { OnImage(*msg); });
  }

 private:
  static double MinInterval(rclcpp::Node& node) {
    const double rate = node.declare_parameter<double>("rate", 3.0);
    return (std::isfinite(rate) && rate > 0.0) ? 1.0 / rate : 0.0;
  }

  static double SanitizeTimeout(double v) {
    return (std::isfinite(v) && v >= 0.0) ? v : 0.5;
  }

  // Emit empty PoseArray once after hand_timeout_ elapses.
  bool ClearDue(const rclcpp::Time& stamp) const {
    if (last_detection_time_.nanoseconds() == 0 || clear_published_) {
      return false;
    }
    if (stamp < last_detection_time_) {
      return true;
    }
    return (stamp - last_detection_time_).seconds() >= hand_timeout_;
  }

  void OnImage(const sensor_msgs::msg::Image& msg) {
    if (pub_->get_subscription_count() == 0) {
      return;
    }
    const rclcpp::Time stamp = now();
    if (last_process_time_.nanoseconds() != 0 &&
        stamp >= last_process_time_ &&
        (stamp - last_process_time_).seconds() < min_interval_) {
      return;
    }
    last_process_time_ = stamp;
    ++process_count_;

    std::optional<HandLandmarks> result;
    try {
      result = detector_->Detect(BgrViewOrConvertFromImageMsg(msg));
    } catch (const std::exception& e) {
      // Log and drop bad frames instead of killing the subscription.
      RCLCPP_ERROR(get_logger(), "手 keypoint 推定に失敗しました: %s", e.what());
      return;
    }

    // Timestamp after inference so slow frames do not eat into hand_timeout_.
    const rclcpp::Time seen_at = now();
    if (!result.has_value()) {
      if (!ClearDue(seen_at)) {
        return;
      }
      clear_published_ = true;
      pub_->publish(BuildPoseArray(msg, std::nullopt));
      RCLCPP_DEBUG(get_logger(), "[%zu] 手なしを確定 (poses 0 で通知)",
                   process_count_);
      return;
    }

    last_detection_time_ = seen_at;
    clear_published_ = false;
    pub_->publish(BuildPoseArray(msg, result));
    RCLCPP_DEBUG(get_logger(), "[%zu] %zu keypoint", process_count_,
                 result->landmarks.size());
  }

  double min_interval_;
  double hand_timeout_;
  rclcpp::Time last_process_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_detection_time_{0, 0, RCL_ROS_TIME};
  std::size_t process_count_ = 0;
  bool clear_published_ = false;
  std::unique_ptr<HandLandmarkDetector> detector_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
};

}  // namespace
}  // namespace umeonigiri_vision

int main(int argc, char** argv) {
  // Catch init exceptions to log reason and exit 1 instead of SIGABRT (134).
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<umeonigiri_vision::HandLandmarksNode>());
    rclcpp::shutdown();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    rclcpp::shutdown();
    rc = 1;
  }
  return rc;
}