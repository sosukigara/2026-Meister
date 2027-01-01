// SPDX-License-Identifier: MIT
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "umeonigiri_vision/image_util.hpp"

namespace umeonigiri_vision {
namespace {

constexpr char kNodeName[] = "pc_camera";
constexpr char kTopic[] = "/camera/image_raw";
constexpr int kDefaultWidth = 640;
constexpr int kDefaultHeight = 480;
constexpr double kDefaultFps = 5.0;
// Bound reconnect log spam when the camera is unplugged: back off up to 5 s and log at most every 5 s.
constexpr auto kRetryInitialDelay = std::chrono::milliseconds(500);
constexpr auto kRetryMaxDelay = std::chrono::milliseconds(5000);
constexpr auto kRetrySleepSlice = std::chrono::milliseconds(50);
constexpr int kOpenErrorLogThrottleMs = 5000;

class PcCameraNode final : public rclcpp::Node {
 public:
  PcCameraNode()
      : rclcpp::Node(kNodeName, rclcpp::NodeOptions().use_intra_process_comms(true)),
        device_(declare_parameter<std::string>("device", "/dev/video0")),
        width_(static_cast<int>(
            std::max<int64_t>(1, declare_parameter<int>("width", kDefaultWidth)))),
        height_(static_cast<int>(
            std::max<int64_t>(1, declare_parameter<int>("height", kDefaultHeight)))),
        fps_(SanitizeFps(declare_parameter<double>("fps", kDefaultFps))),
        frame_id_(declare_parameter<std::string>("frame_id", "camera_optical_frame")),
        pixel_format_(declare_parameter<std::string>("pixel_format", "MJPEG")) {
    pub_ = create_publisher<sensor_msgs::msg::Image>(
        kTopic, rclcpp::QoS(rclcpp::KeepLast(1)));
    // Capture on a dedicated thread; timer + blocking read halves effective rate (e.g. 30fps -> 15Hz).
    capture_thread_ = std::thread([this]() { CaptureLoop(); });
  }

  ~PcCameraNode() override {
    running_ = false;
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    CloseCapture();
  }

 private:
  static double SanitizeFps(double v) {
    return (std::isfinite(v) && v >= 0.0) ? v : kDefaultFps;
  }

  void CloseCapture() {
    if (capture_.isOpened()) {
      capture_.release();
    }
  }

  bool OpenDevice() {
    // Pass integer index when device_ is all digits so V4L2 backend selects correctly.
    const bool numeric = !device_.empty() &&
                         device_.find_first_not_of("0123456789") ==
                             std::string::npos;
    // Open directly into capture_ (avoids cv::VideoCapture move issues on some platforms).
    try {
      if (numeric) {
        capture_.open(std::stoi(device_), cv::CAP_V4L2);
      } else {
        capture_.open(device_, cv::CAP_V4L2);
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kOpenErrorLogThrottleMs,
                           "カメラデバイス '%s' を開けません: %s", device_.c_str(), e.what());
      return false;
    }
    if (!capture_.isOpened()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kOpenErrorLogThrottleMs,
                           "カメラデバイス '%s' を開けません (open failed, backend=%d)",
                           device_.c_str(), cv::CAP_V4L2);
      return false;
    }
    // Request MJPEG for 30fps over USB 2.0 (YUYV caps 640x480 at 10-15fps).
    if (pixel_format_ == "MJPEG") {
      capture_.set(cv::CAP_PROP_FOURCC,
                   cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    }
    capture_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    capture_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    if (fps_ > 0.0) {
      capture_.set(cv::CAP_PROP_FPS, fps_);
    }
    // BUFFERSIZE=2 avoids stale frames while preventing the half-rate (15.6fps) drop seen with BUFFERSIZE=1.
    capture_.set(cv::CAP_PROP_BUFFERSIZE, 2);
    return true;
  }

  void CaptureLoop() {
    while (running_ && rclcpp::ok()) {
      if (!capture_.isOpened()) {
        // Retry with exponential backoff so an unplugged camera does not flood logs.
        if (OpenDevice()) {
          if (retry_pending_) {
            RCLCPP_INFO(get_logger(), "カメラデバイス '%s' を開きました", device_.c_str());
            retry_pending_ = false;
          }
          retry_delay_ = kRetryInitialDelay;
        } else {
          retry_pending_ = true;
          SleepBeforeRetry();
        }
        continue;
      }
      cv::Mat frame;
      if (!capture_.read(frame) || frame.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kOpenErrorLogThrottleMs,
                             "カメラデバイス '%s' のフレーム取得に失敗しました、再接続します",
                             device_.c_str());
        CloseCapture();
        retry_pending_ = true;
        SleepBeforeRetry();
        continue;
      }
      // Rely on CAP_PROP_FPS for pacing; software drop loops beat against camera phase and halve FPS.
      PublishFrame(frame);
    }
  }

  // Sleep in short slices so rclcpp shutdown never waits out the full backoff.
  void SleepBeforeRetry() {
    const auto delay = retry_delay_;
    for (auto slept = std::chrono::milliseconds::zero();
         slept < delay && running_ && rclcpp::ok();
         slept += kRetrySleepSlice) {
      std::this_thread::sleep_for(std::min(kRetrySleepSlice, delay - slept));
    }
    retry_delay_ = std::min(retry_delay_ * 2, kRetryMaxDelay);
  }

  void PublishFrame(const cv::Mat& frame) {
    if (!rclcpp::ok()) {
      return;
    }
    try {
      auto msg = std::make_unique<sensor_msgs::msg::Image>(ImageMsgFromBgr(frame));
      // Reconstruct capture time from V4L2 monotonic buffer timestamp.
      double age_s = 0.0;
      const double pos_ms = capture_.get(cv::CAP_PROP_POS_MSEC);
      if (pos_ms > 0.0) {
        const double mono_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const double candidate = (mono_ms - pos_ms) / 1000.0;
        // Clamp to [0, 0.5]s to ignore non-monotonic backend timestamps.
        if (candidate >= 0.0 && candidate <= 0.5) {
          age_s = candidate;
        }
      }
      const rclcpp::Time current = now();
      const rclcpp::Duration age = rclcpp::Duration::from_seconds(age_s);
      msg->header.stamp =
          (current.nanoseconds() > age.nanoseconds()) ? (current - age) : current;
      msg->header.frame_id = frame_id_;
      pub_->publish(std::move(msg));
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "フレーム配信に失敗しました: %s", e.what());
    }
  }

  std::string device_;
  int width_;
  int height_;
  double fps_;
  std::string frame_id_;
  std::string pixel_format_;
  cv::VideoCapture capture_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  std::thread capture_thread_;
  std::atomic<bool> running_{true};
  // Touched only by capture_thread_ after construction.
  std::chrono::milliseconds retry_delay_{kRetryInitialDelay};
  bool retry_pending_{false};
};

}  // namespace
}  // namespace umeonigiri_vision

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<umeonigiri_vision::PcCameraNode>());
  rclcpp::shutdown();
  return 0;
}