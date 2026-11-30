// High-speed C++17 OpenCV coarse-to-fine HSV + YOLO-hybrid target detector node.

#include <algorithm>
#include <chrono>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include "vision_msgs/msg/detection2_d.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/object_hypothesis_with_pose.hpp"

#include "umeonigiri_moveit_config/color_detector.hpp"

namespace
{

class SimTargetDetectorNode : public rclcpp::Node {
public:
  SimTargetDetectorNode()
  : Node("sim_target_detector")
  {
    mode_ = this->declare_parameter<std::string>("detector_mode", "hybrid");
    const auto image_topic =
      this->declare_parameter<std::string>("image_topic", "/arm_camera/image_raw");
    const auto yolo_topic =
      this->declare_parameter<std::string>("yolo_topic", "/yolo/detections");
    min_area_px_ = this->declare_parameter<double>("min_area_px", 250.0);
    max_area_ratio_ = this->declare_parameter<double>("max_area_ratio", 0.35);
    downsample_ = this->declare_parameter<int>("downsample", 2);
    yolo_stale_sec_ = this->declare_parameter<double>("yolo_stale_sec", 0.45);
    publish_hud_ = this->declare_parameter<bool>("publish_hud", true);
    compressed_hud_rate_hz_ = this->declare_parameter<double>("compressed_hud_rate_hz", 2.0);
    compressed_hud_jpeg_quality_ = this->declare_parameter<int>("compressed_hud_jpeg_quality", 75);

    det_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", 10);
    hud_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/detection_image", 5);
    compressed_hud_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/detection_image/compressed", 5);

    auto img_qos = rclcpp::SensorDataQoS();
    img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        image_topic,
        img_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {on_image(*msg);});

    if (mode_ == "hybrid") {
      yolo_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
          yolo_topic,
          10,
        [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(mtx_);
          latest_yolo_ = *msg;
          latest_yolo_time_ = std::chrono::steady_clock::now();
          has_yolo_ = true;
          });
    }

    state_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/auto_grasp/state",
        10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        grasp_state_ = msg->data;
        });

    target_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/auto_grasp/active_target",
        10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        active_target_ = msg->data;
        });

    last_frame_tp_ = std::chrono::steady_clock::now();
    last_compressed_hud_tp_ = last_frame_tp_;
    RCLCPP_INFO(
        this->get_logger(),
        "C++ sim_target_detector ready (mode=%s, image=%s, downsample=%d, compressed_hud=%.1f Hz)",
        mode_.c_str(),
        image_topic.c_str(),
        downsample_,
        compressed_hud_rate_hz_);
  }

private:
  static bool decode_to_bgr(const sensor_msgs::msg::Image & msg, cv::Mat & bgr_out)
  {
    if (msg.height == 0 || msg.width == 0 || msg.data.empty()) {
      return false;
    }
    const int h = static_cast<int>(msg.height);
    const int w = static_cast<int>(msg.width);
    if (msg.encoding == "bgr8") {
      bgr_out = cv::Mat(h, w, CV_8UC3, const_cast<uint8_t *>(msg.data.data()), msg.step).clone();
      return true;
    }
    if (msg.encoding == "rgb8") {
      cv::Mat rgb(h, w, CV_8UC3, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(rgb, bgr_out, cv::COLOR_RGB2BGR);
      return true;
    }
    if (msg.encoding == "bgra8") {
      cv::Mat bgra(h, w, CV_8UC4, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(bgra, bgr_out, cv::COLOR_BGRA2BGR);
      return true;
    }
    if (msg.encoding == "rgba8") {
      cv::Mat rgba(h, w, CV_8UC4, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(rgba, bgr_out, cv::COLOR_RGBA2BGR);
      return true;
    }
    return false;
  }

  void on_image(const sensor_msgs::msg::Image & msg)
  {
    cv::Mat bgr;
    if (!decode_to_bgr(msg, bgr)) {
      return;
    }

    const auto now_tp = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now_tp - last_frame_tp_).count();
    last_frame_tp_ = now_tp;
    if (dt > 1e-4) {
      fps_ema_ = 0.85 * fps_ema_ + 0.15 * (1.0 / dt);
    }

    const auto color_dets = detector_.detect(bgr, min_area_px_, max_area_ratio_, downsample_);

    vision_msgs::msg::Detection2DArray out;
    out.header = msg.header;

    std::vector<umeonigiri_grasp::ColorDetection> hud_dets = color_dets;
    bool used_yolo = false;
    std::string state_copy;
    std::string target_copy;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      state_copy = grasp_state_;
      target_copy = active_target_;
      if (mode_ == "hybrid" && has_yolo_ && !latest_yolo_.detections.empty()) {
        const double age = std::chrono::duration<double>(now_tp - latest_yolo_time_).count();
        if (age <= yolo_stale_sec_) {
          // Prefer color-labeled sim detections when available; merge non-overlapping YOLO hits.
          used_yolo = true;
          for (const auto & ydet : latest_yolo_.detections) {
            bool overlaps = false;
            for (const auto & cd : color_dets) {
              const double dx = std::abs(ydet.bbox.center.position.x - cd.cx);
              const double dy = std::abs(ydet.bbox.center.position.y - cd.cy);
              if (dx < 0.5 * cd.width && dy < 0.5 * cd.height) {
                overlaps = true;
                break;
              }
            }
            if (!overlaps) {
              out.detections.push_back(ydet);
            }
          }
        }
      }
    }

    for (const auto & d : color_dets) {
      vision_msgs::msg::Detection2D det;
      det.header = msg.header;
      det.id = d.label;
      det.bbox.center.position.x = d.cx;
      det.bbox.center.position.y = d.cy;
      det.bbox.size_x = d.width;
      det.bbox.size_y = d.height;
      vision_msgs::msg::ObjectHypothesisWithPose hyp;
      hyp.hypothesis.class_id = d.class_id;
      hyp.hypothesis.score = d.score;
      det.results.push_back(hyp);
      out.detections.push_back(std::move(det));
    }

    det_pub_->publish(out);

    const bool want_raw_hud = publish_hud_ && hud_pub_->get_subscription_count() > 0;
    bool want_compressed_hud = false;
    // Publish a throttled JPEG HUD stream for lightweight rosbag diagnostics without
    // incurring encoding overhead when no recorder/viewer subscribes.
    if (publish_hud_ && compressed_hud_rate_hz_ > 0.0 &&
      compressed_hud_pub_->get_subscription_count() > 0)
    {
      const double since_last =
        std::chrono::duration<double>(now_tp - last_compressed_hud_tp_).count();
      if (!has_compressed_hud_ || since_last >= (1.0 / compressed_hud_rate_hz_)) {
        want_compressed_hud = true;
      }
    }

    if (want_raw_hud || want_compressed_hud) {
      detector_.draw_hud(
          bgr,
          hud_dets,
          used_yolo ? "HYBRID(YOLO+HSV)" : "HSV-FINE",
          state_copy,
          target_copy,
          fps_ema_);
      if (want_raw_hud) {
        sensor_msgs::msg::Image hud_msg;
        hud_msg.header = msg.header;
        hud_msg.height = static_cast<uint32_t>(bgr.rows);
        hud_msg.width = static_cast<uint32_t>(bgr.cols);
        hud_msg.encoding = "bgr8";
        hud_msg.is_bigendian = 0;
        hud_msg.step = static_cast<uint32_t>(bgr.cols * 3);
        const size_t nbytes = static_cast<size_t>(bgr.rows) * hud_msg.step;
        hud_msg.data.resize(nbytes);
        if (bgr.isContinuous()) {
          std::memcpy(hud_msg.data.data(), bgr.data, nbytes);
        } else {
          for (int r = 0; r < bgr.rows; ++r) {
            std::memcpy(hud_msg.data.data() + r * hud_msg.step, bgr.ptr(r), hud_msg.step);
          }
        }
        hud_pub_->publish(hud_msg);
      }
      if (want_compressed_hud) {
        std::vector<uchar> jpeg_buf;
        const std::vector<int> encode_params = {
          cv::IMWRITE_JPEG_QUALITY, std::clamp(compressed_hud_jpeg_quality_, 10, 95)};
        if (cv::imencode(".jpg", bgr, jpeg_buf, encode_params)) {
          sensor_msgs::msg::CompressedImage cmsg;
          cmsg.header = msg.header;
          cmsg.format = "jpeg";
          cmsg.data.assign(jpeg_buf.begin(), jpeg_buf.end());
          compressed_hud_pub_->publish(cmsg);
          last_compressed_hud_tp_ = now_tp;
          has_compressed_hud_ = true;
        }
      }
    }
  }

  umeonigiri_grasp::FastColorDetector detector_;
  std::string mode_;
  double min_area_px_ = 250.0;
  double max_area_ratio_ = 0.35;
  int downsample_ = 2;
  double yolo_stale_sec_ = 0.45;
  bool publish_hud_ = true;
  double compressed_hud_rate_hz_ = 2.0;
  int compressed_hud_jpeg_quality_ = 75;

  std::mutex mtx_;
  vision_msgs::msg::Detection2DArray latest_yolo_;
  std::chrono::steady_clock::time_point latest_yolo_time_;
  bool has_yolo_ = false;
  std::string grasp_state_ = "INIT";
  std::string active_target_;

  std::chrono::steady_clock::time_point last_frame_tp_;
  std::chrono::steady_clock::time_point last_compressed_hud_tp_;
  bool has_compressed_hud_ = false;
  double fps_ema_ = 30.0;

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr det_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr hud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_hud_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr yolo_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr target_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimTargetDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
