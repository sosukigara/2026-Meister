// High-speed C++17 color-agnostic visual landmark & YOLO sub-pixel refinement node.
// Zero HSV / color thresholding: uses YOLO detections refined to sub-pixel grayscale
// centroids, with an optional grayscale structural landmark fallback when no YOLO stream runs.

#include <algorithm>
#include <chrono>
#include <cmath>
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

#include "umeonigiri_moveit_config/visual_landmark_detector.hpp"

namespace
{

class SimTargetDetectorNode : public rclcpp::Node {
public:
  SimTargetDetectorNode()
  : Node("sim_target_detector")
  {
    // Supported modes: "yolo" (YOLO + sub-pixel refinement), "vision" (grayscale structural
    // landmarks, no color), or "yolo_or_vision" (YOLO preferred, structural fallback if stale).
    mode_ = this->declare_parameter<std::string>("detector_mode", "yolo_or_vision");
    const auto image_topic =
      this->declare_parameter<std::string>("image_topic", "/arm_camera/image_raw");
    const auto yolo_topic =
      this->declare_parameter<std::string>("yolo_topic", "/yolo/detections");
    min_area_px_ = this->declare_parameter<double>("min_area_px", 350.0);
    max_area_ratio_ = this->declare_parameter<double>("max_area_ratio", 0.25);
    yolo_stale_sec_ = this->declare_parameter<double>("yolo_stale_sec", 0.45);
    overhead_roi_lock_ = this->declare_parameter<bool>("overhead_roi_lock", true);
    overhead_roi_radius_px_ = this->declare_parameter<double>("overhead_roi_radius_px", 150.0);
    // Exclude bottom 22% of the wrist-mounted camera image where the gripper jaws protrude
    // (jaw tips project up to ~18% from bottom in 640x360 EMEET C960) so the arm never self-triggers.
    self_mask_bottom_ratio_ = std::clamp(
        this->declare_parameter<double>("self_mask_bottom_ratio", 0.22), 0.0, 0.45);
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

    if (mode_ != "vision") {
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
        "C++ visual_landmark detector ready (mode=%s, no-color, self_mask_bottom=%.0f%%, image=%s, yolo=%s)",
        mode_.c_str(),
        self_mask_bottom_ratio_ * 100.0,
        image_topic.c_str(),
        yolo_topic.c_str());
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
    if (msg.encoding == "mono8") {
      cv::Mat mono(h, w, CV_8UC1, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(mono, bgr_out, cv::COLOR_GRAY2BGR);
      return true;
    }
    return false;
  }

  static bool is_vision_active_state(const std::string & state)
  {
    return state.empty() || state.rfind("INIT", 0) == 0 ||
           state.rfind("SEARCHING", 0) == 0 || state.rfind("VISUAL_ALIGN", 0) == 0;
  }

  std::vector<umeonigiri_grasp::VisualLandmark> detect_structural_fast(
    const cv::Mat & bgr, double eff_min_area) const
  {
    if (bgr.cols <= 640) {
      return detector_.detect_structural_landmarks(
          bgr, eff_min_area, max_area_ratio_, self_mask_bottom_ratio_);
    }
    const double inv_scale = 640.0 / static_cast<double>(bgr.cols);
    const double scale = static_cast<double>(bgr.cols) / 640.0;
    const int small_h = std::max(1, static_cast<int>(std::lround(bgr.rows * inv_scale)));
    cv::Mat small;
    cv::resize(bgr, small, cv::Size(640, small_h), 0.0, 0.0, cv::INTER_LINEAR);
    auto lms = detector_.detect_structural_landmarks(
        small, min_area_px_, max_area_ratio_, self_mask_bottom_ratio_);
    for (auto & lm : lms) {
      lm.cx *= scale;
      lm.cy *= scale;
      lm.width *= scale;
      lm.height *= scale;
      lm.area *= scale * scale;
    }
    return lms;
  }

  void on_image(const sensor_msgs::msg::Image & msg)
  {
    const auto now_tp = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now_tp - last_frame_tp_).count();
    last_frame_tp_ = now_tp;
    if (dt > 1e-4) {
      fps_ema_ = 0.85 * fps_ema_ + 0.15 * (1.0 / dt);
    }

    vision_msgs::msg::Detection2DArray yolo_copy;
    bool yolo_fresh = false;
    std::string state_copy;
    std::string target_copy;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      state_copy = grasp_state_;
      target_copy = active_target_;
      if (has_yolo_) {
        const double age = std::chrono::duration<double>(now_tp - latest_yolo_time_).count();
        if (age <= yolo_stale_sec_) {
          yolo_copy = latest_yolo_;
          yolo_fresh = true;
        }
      }
    }

    const bool want_raw_hud = publish_hud_ && hud_pub_->get_subscription_count() > 0;
    bool want_compressed_hud = false;
    if (publish_hud_ && compressed_hud_rate_hz_ > 0.0 &&
      compressed_hud_pub_->get_subscription_count() > 0)
    {
      const double since_last =
        std::chrono::duration<double>(now_tp - last_compressed_hud_tp_).count();
      if (!has_compressed_hud_ || since_last >= (1.0 / compressed_hud_rate_hz_)) {
        want_compressed_hud = true;
      }
    }

    const bool vision_active = is_vision_active_state(state_copy);
    if (!vision_active && !want_raw_hud && !want_compressed_hud) {
      return;
    }

    cv::Mat bgr;
    if (!decode_to_bgr(msg, bgr)) {
      return;
    }

    std::vector<umeonigiri_grasp::VisualLandmark> landmarks;
    std::string active_mode_tag = "IDLE";

    if (vision_active) {
      std::vector<umeonigiri_grasp::VisualLandmark> yolo_lms;
      const bool has_fresh_yolo =
        (mode_ != "vision" && yolo_fresh && !yolo_copy.detections.empty());
      if (has_fresh_yolo) {
        yolo_lms.reserve(yolo_copy.detections.size());
        for (const auto & ydet : yolo_copy.detections) {
          if (ydet.results.empty()) {continue;}
          if (umeonigiri_grasp::VisualLandmarkDetector::is_in_bottom_exclusion(
                  ydet.bbox.center.position.y, bgr.rows, self_mask_bottom_ratio_))
          {
            continue;
          }
          const auto & hyp = ydet.results[0].hypothesis;
          const std::string lbl = ydet.id.empty() ? hyp.class_id : ydet.id;
          auto refined = detector_.refine_yolo_box(
              bgr,
              lbl,
              hyp.class_id,
              hyp.score,
              ydet.bbox.center.position.x,
              ydet.bbox.center.position.y,
              ydet.bbox.size_x,
              ydet.bbox.size_y);
          if (umeonigiri_grasp::VisualLandmarkDetector::is_in_bottom_exclusion(
                  refined.cy, bgr.rows, self_mask_bottom_ratio_))
          {
            continue;
          }
          yolo_lms.push_back(std::move(refined));
        }
      }

      // Scale pixel thresholds proportionally from 640px reference so 1080p (EMEET C960)
      // and 640x480 streams maintain identical physical size and angular ROI gates.
      const double res_scale = std::max(1.0, static_cast<double>(bgr.cols) / 640.0);
      const double eff_min_area = min_area_px_ * res_scale * res_scale;
      const double eff_roi_radius = overhead_roi_radius_px_ * res_scale;

      const bool in_visual_align = (state_copy.rfind("VISUAL_ALIGN", 0) == 0);
      active_mode_tag = "YOLO+SUBPIXEL";

      if (in_visual_align && overhead_roi_lock_) {
        // Phase-aware overhead IBVS lock: always publish the center-ROI physical landmark
        // first so unrelated/out-of-class YOLO boxes can never mask the IBVS target.
        if (auto center_lm = detector_.detect_overhead_center_landmark(
                bgr, eff_roi_radius, eff_min_area, max_area_ratio_, self_mask_bottom_ratio_))
        {
          landmarks.push_back(std::move(*center_lm));
        }
        if (!yolo_lms.empty()) {
          landmarks = umeonigiri_grasp::VisualLandmarkDetector::fuse_yolo_and_structural(
              landmarks, yolo_lms);
        }
        active_mode_tag = yolo_lms.empty() ? "IBVS-ROI" : "YOLO+IBVS-ROI";
      } else if (mode_ == "vision") {
        landmarks = detect_structural_fast(bgr, eff_min_area);
        active_mode_tag = "VISION-STRUCT";
      } else if (mode_ == "yolo_or_vision") {
        // Spatial fusion: keep all YOLO detections (semantic priority) and supplement any
        // missed/out-of-domain physical objects via shadow-rejected structural landmarks.
        const auto struct_lms = detect_structural_fast(bgr, eff_min_area);
        landmarks = umeonigiri_grasp::VisualLandmarkDetector::fuse_yolo_and_structural(
            yolo_lms, struct_lms);
        active_mode_tag = yolo_lms.empty() ? "VISION-STRUCT" : "YOLO+STRUCT";
      } else {
        landmarks = std::move(yolo_lms);
        active_mode_tag = "YOLO-STRICT";
      }

      vision_msgs::msg::Detection2DArray out;
      out.header = msg.header;
      out.detections.reserve(landmarks.size());
      for (const auto & lm : landmarks) {
        vision_msgs::msg::Detection2D det;
        det.header = msg.header;
        det.id = lm.label;
        det.bbox.center.position.x = lm.cx;
        det.bbox.center.position.y = lm.cy;
        det.bbox.size_x = lm.width;
        det.bbox.size_y = lm.height;
        vision_msgs::msg::ObjectHypothesisWithPose hyp;
        hyp.hypothesis.class_id = lm.class_id;
        hyp.hypothesis.score = lm.score;
        det.results.push_back(hyp);
        out.detections.push_back(std::move(det));
      }
      det_pub_->publish(out);
    }

    if (want_raw_hud || want_compressed_hud) {
      detector_.draw_hud(
          bgr,
          landmarks,
          active_mode_tag,
          state_copy,
          target_copy,
          fps_ema_,
          self_mask_bottom_ratio_);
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
        cv::Mat hud_small;
        const cv::Mat * encode_src = &bgr;
        if (bgr.cols > 640) {
          const int sh = std::max(1, static_cast<int>(std::lround(bgr.rows * (640.0 / bgr.cols))));
          cv::resize(bgr, hud_small, cv::Size(640, sh), 0.0, 0.0, cv::INTER_AREA);
          encode_src = &hud_small;
        }
        std::vector<uchar> jpeg_buf;
        const std::vector<int> encode_params = {
          cv::IMWRITE_JPEG_QUALITY, std::clamp(compressed_hud_jpeg_quality_, 10, 95)};
        if (cv::imencode(".jpg", *encode_src, jpeg_buf, encode_params)) {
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

  umeonigiri_grasp::VisualLandmarkDetector detector_;
  std::string mode_;
  double min_area_px_ = 350.0;
  double max_area_ratio_ = 0.25;
  double yolo_stale_sec_ = 0.45;
  bool overhead_roi_lock_ = true;
  double overhead_roi_radius_px_ = 150.0;
  double self_mask_bottom_ratio_ = 0.22;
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
  // Cap OpenCV worker pool to 1 thread to avoid contending with Gazebo & Nav2.
  cv::setNumThreads(1);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimTargetDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
