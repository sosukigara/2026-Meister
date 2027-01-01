#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
#endif
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>

#include "umeonigiri_vision/box_background_filter.hpp"
#include "umeonigiri_vision/box_center_filter.hpp"
#include "umeonigiri_vision/coord_transform.hpp"
#include "umeonigiri_vision/cross_class_nms.hpp"
#include "umeonigiri_vision/detection_msg.hpp"
#include "umeonigiri_vision/grasp_estimator.hpp"
#include "umeonigiri_vision/image_enhancer.hpp"
#include "umeonigiri_vision/image_util.hpp"
#include "umeonigiri_vision/multi_object_tracker.hpp"
#include "umeonigiri_vision/publish_rate_gate.hpp"
#include "umeonigiri_vision/rknn_fastsam.hpp"
#include "umeonigiri_vision/rknn_yolo.hpp"
#include "umeonigiri_vision/ros_parameter.hpp"

namespace umeonigiri_vision
{
namespace
{

constexpr int kCaptureWidth = 640;
constexpr int kCaptureHeight = 360;

bool ValidPowerLineHz(int64_t v)
{
  return v == 0 || v == 50 || v == 60;
}

bool ValidExposure(int64_t v)
{
  return v == -1 || (v >= 1 && v <= std::numeric_limits<int>::max());
}

bool ValidWbTemp(int64_t v)
{
  return v == -1 || (v >= 2800 && v <= 6500);
}

bool ValidBacklightComp(int64_t v)
{
  return v == -1 || (v >= 0 && v <= 160);
}

bool ValidSharpness(int64_t v)
{
  return v == -1 || (v >= 0 && v <= 6);
}

bool ValidContrast(int64_t v)
{
  return v == -1 || (v >= 0 && v <= 64);
}

struct V4l2CameraConfig
{
  bool dynamic_fps = false;      // false -> V4L2_CID_EXPOSURE_AUTO_PRIORITY=0 (anti-blur / fixed 30fps)
  int power_line_hz = 50;        // 50, 60, or 0 (disabled)
  int exposure = -1;             // -1 = auto (Aperture Priority), >=1 = manual exposure_time_absolute
  int wb_temp = -1;              // -1 = auto WB, >=2800 = manual white_balance_temperature [K]
  int backlight_comp = -1;       // -1 = leave default, >=0 = V4L2_CID_BACKLIGHT_COMPENSATION
  int sharpness = -1;            // -1 = leave default, 0..6 = V4L2_CID_SHARPNESS
  int contrast = -1;             // -1 = leave default, 0..64 = V4L2_CID_CONTRAST
};

#ifdef __linux__
bool SetV4l2Ctrl(int fd, uint32_t id, int32_t value)
{
  v4l2_control ctrl{};
  ctrl.id = id;
  ctrl.value = value;
  return ::ioctl(fd, VIDIOC_S_CTRL, &ctrl) == 0;
}

void ApplyV4l2CameraControls(
  const std::string & device, const V4l2CameraConfig & cfg, const rclcpp::Logger & logger)
{
  std::string path = device;
  const bool numeric = !device.empty() &&
    device.find_first_not_of("0123456789") == std::string::npos;
  if (numeric) {
    path = "/dev/video" + device;
  }
  const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
  if (fd < 0) {
    RCLCPP_WARN(logger, "V4L2 制御用にデバイスを開けません: %s", path.c_str());
    return;
  }
  int plf = 0;
  if (cfg.power_line_hz == 50) {
    plf = 1;
  } else if (cfg.power_line_hz == 60) {
    plf = 2;
  }
  SetV4l2Ctrl(fd, V4L2_CID_POWER_LINE_FREQUENCY, plf);
  SetV4l2Ctrl(fd, V4L2_CID_EXPOSURE_AUTO_PRIORITY, cfg.dynamic_fps ? 1 : 0);
  if (cfg.exposure >= 1) {
    SetV4l2Ctrl(fd, V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL);
    SetV4l2Ctrl(fd, V4L2_CID_EXPOSURE_ABSOLUTE, cfg.exposure);
  } else {
    SetV4l2Ctrl(fd, V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_APERTURE_PRIORITY);
  }
  if (cfg.wb_temp >= 2800) {
    SetV4l2Ctrl(fd, V4L2_CID_AUTO_WHITE_BALANCE, 0);
    SetV4l2Ctrl(fd, V4L2_CID_WHITE_BALANCE_TEMPERATURE, cfg.wb_temp);
  } else {
    SetV4l2Ctrl(fd, V4L2_CID_AUTO_WHITE_BALANCE, 1);
  }
  if (cfg.backlight_comp >= 0) {
    SetV4l2Ctrl(fd, V4L2_CID_BACKLIGHT_COMPENSATION, cfg.backlight_comp);
  }
  if (cfg.sharpness >= 0) {
    SetV4l2Ctrl(fd, V4L2_CID_SHARPNESS, cfg.sharpness);
  }
  if (cfg.contrast >= 0) {
    SetV4l2Ctrl(fd, V4L2_CID_CONTRAST, cfg.contrast);
  }
  ::close(fd);
  RCLCPP_INFO(
    logger,
    "V4L2 カメラ制御適用 (%s): dynamic_fps=%s, power_line=%dHz, exposure=%d, wb_temp=%d, sharp=%d, contrast=%d",
    path.c_str(), cfg.dynamic_fps ? "on" : "off", cfg.power_line_hz, cfg.exposure, cfg.wb_temp,
    cfg.sharpness, cfg.contrast);
}
#else
void ApplyV4l2CameraControls(
  const std::string &, const V4l2CameraConfig &, const rclcpp::Logger &)
{
}
#endif

}  // namespace

class YoloGraspNode
{
public:
  YoloGraspNode(
    const rclcpp::Node::SharedPtr & node, const std::string & model, const std::string & device,
    float conf, float iou, const std::string & labels_csv, double display_fps,
    const std::string & image_topic, bool topic_input, double detection_fps,
    const std::string & frame_id, double output_fps, int annotated_width,
    int npu_workers, bool tracker_enabled, int tracker_min_hits, int tracker_max_missed,
    bool class_agnostic_grasp_fallback, const std::string & fastsam_model,
    bool compute_grasp_in_node = true,
    int capture_width = kCaptureWidth, int capture_height = kCaptureHeight,
    float roi_zoom_ratio = 1.0F,
    V4l2CameraConfig camera_cfg = V4l2CameraConfig{},
    bool dual_scale_enabled = true,
    float dual_scale_zoom = 0.55F,
    int coord_width = kCaptureWidth,
    int coord_height = kCaptureHeight,
    int tracker_max_emit_missed = -1,
    bool auto_low_light_enhance = true)
  : node_(node), device_(device), conf_(conf), iou_(iou),
    roi_zoom_ratio_(std::clamp(roi_zoom_ratio, 0.35F, 1.0F)),
    dual_scale_enabled_(dual_scale_enabled),
    dual_scale_zoom_(std::clamp(dual_scale_zoom, 0.35F, 0.90F)),
    auto_low_light_enhance_(auto_low_light_enhance),
    camera_cfg_(camera_cfg),
    topic_input_(topic_input),
    frame_id_(frame_id), display_period_(display_fps > 0.0 ? 1.0 / display_fps : 0.0),
    output_period_(output_fps > 0.0 ? 1.0 / output_fps : 0.0),
    annotated_width_(annotated_width),
    capture_width_(std::clamp(capture_width, 160, 3840)),
    capture_height_(std::clamp(capture_height, 120, 2160)),
    coord_width_(std::max(0, coord_width)),
    coord_height_(std::max(0, coord_height)),
    tracker_enabled_(tracker_enabled),
    class_agnostic_grasp_fallback_(class_agnostic_grasp_fallback),
    compute_grasp_in_node_(compute_grasp_in_node),
    detector_(model, npu_workers), labels_(LoadLabels(labels_csv)),
    publish_gate_(detection_fps),
    // Allow 5% jitter margin so 15 Hz display locks cleanly onto a 30 Hz USB camera without skipping to 10 Hz.
    display_gate_(display_fps > 0.0 ? display_fps * 1.05 : 0.0),
    tracker_(MakeTrackerConfig(tracker_min_hits, tracker_max_missed, conf, tracker_max_emit_missed)),
    fastsam_(fastsam_model.empty() ? nullptr : std::make_unique<RknnFastSam>(fastsam_model))
  {
    if (!detector_.ok()) {
      throw std::runtime_error("RKNN モデルを読めません: " + model);
    }
    if (!fastsam_model.empty() && (!fastsam_ || !fastsam_->ok())) {
      RCLCPP_WARN(node_->get_logger(),
        "FastSAM モデルの読み込みに失敗したため輪郭フォールバックを使用します: %s",
        fastsam_model.c_str());
    }
    fastsam_all_enabled_ = fastsam_ && fastsam_->ok() &&
      DeclareOrGetParameter<bool>(node_, "fastsam_all_enabled", true);
    {
      const double v = DeclareOrGetParameter<double>(node_, "fastsam_all_interval_s", 0.05);
      fastsam_all_interval_s_ = std::isfinite(v) ? std::clamp(v, 0.05, 10.0) : 0.05;
      const double c = DeclareOrGetParameter<double>(node_, "fastsam_all_conf", 0.30);
      fastsam_all_conf_ = std::isfinite(c) ? static_cast<float>(std::clamp(c, 0.05, 0.95)) : 0.30F;
      const double lo = DeclareOrGetParameter<double>(node_, "fastsam_min_area_ratio", 0.0015);
      fastsam_min_area_ratio_ = std::isfinite(lo)
        ? static_cast<float>(std::clamp(lo, 0.0, 0.5)) : 0.0015F;
      const double hi = DeclareOrGetParameter<double>(node_, "fastsam_max_area_ratio", 0.35);
      fastsam_max_area_ratio_ = std::isfinite(hi)
        ? static_cast<float>(std::clamp(hi, 0.005, 1.0)) : 0.35F;
    }
    if (fastsam_all_enabled_) {
      TrackerConfig fs_cfg{};
      fs_cfg.min_hits = 2;
      fs_cfg.max_missed = 3;
      fs_cfg.max_emit_missed = 1;
      fs_cfg.high_score_thres = fastsam_all_conf_;
      fs_cfg.low_spawn_thres = fastsam_all_conf_;
      fs_cfg.adaptive_smoothing = true;
      fs_cfg.min_alpha = 0.25F;
      fs_cfg.jitter_deadzone_px = 6.0F;
      fastsam_tracker_ = MultiObjectTracker(fs_cfg);
      RCLCPP_INFO(node_->get_logger(),
        "FastSAM クラス不問検出を有効化 (専用トラッカー安定化): interval=%.2fs conf=%.2f area=[%.4f, %.2f]",
        fastsam_all_interval_s_, fastsam_all_conf_,
        fastsam_min_area_ratio_, fastsam_max_area_ratio_);
    }
    const bool fastsam_refine_req =
      DeclareOrGetParameter<bool>(node_, "fastsam_refine_target", true);
    fastsam_refine_target_ =
      fastsam_refine_req && fastsam_ && fastsam_->ok() && !fastsam_all_enabled_;
    {
      const double rv = DeclareOrGetParameter<double>(node_, "fastsam_refine_interval_s", 0.25);
      fastsam_refine_interval_s_ = std::isfinite(rv) ? std::clamp(rv, 0.1, 2.0) : 0.25;
    }
    if (fastsam_refine_target_) {
      RCLCPP_INFO(node_->get_logger(),
        "FastSAM Core2 非同期トップターゲット把持精密化を有効化: interval=%.2fs",
        fastsam_refine_interval_s_);
    }
    pub_detections_ = node_->create_publisher<vision_msgs::msg::Detection2DArray>("detections", 10);
    // Match Web UI SensorDataQoS to drop stale annotated frames.
    pub_annotated_ = node_->create_publisher<sensor_msgs::msg::Image>(
      "detection_image", rclcpp::SensorDataQoS());
    pub_grasp_ = node_->create_publisher<sensor_msgs::msg::Image>(
      "grasp_image", rclcpp::SensorDataQoS());
    pub_target_ = node_->create_publisher<vision_msgs::msg::Detection2DArray>(
      "target", rclcpp::QoS(rclcpp::KeepLast(1)));
    srv_grasp_once_ = node_->create_service<std_srvs::srv::Trigger>(
      "grasp_once",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr res) { OnGraspOnce(res); });
    param_cb_handle_ = node_->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) { return OnSetParameters(params); });

    if (topic_input) {
      if (image_topic.empty()) {
        throw std::runtime_error("トピック入力を指定するには image_topic が必要です");
      }
      image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {OnImage(msg);});
      RCLCPP_INFO(node_->get_logger(),
        "NPU 検出を開始: 入力トピック %s, NPUワーカー %zu, ラベル %zu 件, トラッカ=%s",
        image_topic.c_str(), detector_.worker_count(), labels_.size(),
        tracker_enabled_ ? "on" : "off");
      return;
    }

    if (!OpenCapture()) {
      // Do not fail construction: CaptureLoop() owns camera reconnect/retry every 200 ms.
      RCLCPP_WARN(node_->get_logger(),
        "カメラを開けません (CaptureLoop で再接続を継続します): %s", device.c_str());
    } else {
      RCLCPP_INFO(node_->get_logger(),
      "NPU 検出を開始: 入力 %d, NPUワーカー %zu, カメラ %dx%d, 出力 %.1fHz%s, マルチスケール=%s(%.2f), ラベル %zu 件",
      detector_.input_size(), detector_.worker_count(), capture_width_, capture_height_,
      output_period_ > 0.0 ? 1.0 / output_period_ : 0.0,
      output_period_ > 0.0 ? " 固定" : " (カメラ同期)",
        (dual_scale_enabled_.load() && detector_.worker_count() >= 3) ? "3コア並列タイル" :
        ((dual_scale_enabled_.load() && detector_.worker_count() >= 2) ? "2段ズーム" : "off"),
        dual_scale_zoom_.load(), labels_.size());
    }
  }

  void RunOnce(const std::string & image_path)
  {
    cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);
    if (image.empty()) {
      throw std::runtime_error("画像を読めません: " + image_path);
    }
    const float cur_conf = conf_.load(std::memory_order_relaxed);
    const float cur_iou = iou_.load(std::memory_order_relaxed);
    auto boxes = (dual_scale_enabled_.load(std::memory_order_relaxed) && detector_.worker_count() >= 2)
      ? detector_.DetectDualScale(0, 1, image, cur_conf, cur_iou, dual_scale_zoom_.load(std::memory_order_relaxed))
      : detector_.Detect(image, cur_conf, cur_iou);
    std::vector<GraspTarget> grasps(boxes.size());
    std::vector<char> valid(boxes.size(), 0);
    for (size_t i = 0; i < boxes.size(); ++i) {
      valid[i] = ComputeGrasp(image, boxes[i], grasps[i]) ? 1 : 0;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      boxes_ = std::move(boxes);
      grasps_ = std::move(grasps);
      valid_ = std::move(valid);
    }
    ComposeAndPublish(image, node_->now());
    size_t det_count = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      det_count = boxes_.size();
    }
    RCLCPP_INFO(node_->get_logger(), "静止画像: 検出 %zu 件  推論 %.1f ms", det_count,
      detector_.last_infer_ms());
    std::this_thread::sleep_for(std::chrono::seconds(2));
  }

  ~YoloGraspNode()
  {
    Stop();
  }

  void StartBackground()
  {
    if (started_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    const size_t n_workers = detector_.worker_count();
    const size_t n_loops =
      (dual_scale_enabled_.load(std::memory_order_relaxed) && n_workers >= 2) ? 1 : n_workers;
    infer_workers_.reserve(n_loops);
    for (size_t w = 0; w < n_loops; ++w) {
      infer_workers_.emplace_back([this, w] {InferLoop(w);});
    }
    if (!topic_input_ && output_period_ > 0.0) {
      publish_thread_ = std::thread([this] {PublishLoop();});
    }
    if (!topic_input_) {
      capture_thread_ = std::thread([this] {
        try {
          CaptureLoop();
        } catch (const std::exception & e) {
          RCLCPP_ERROR(node_->get_logger(), "カメラキャプチャループで例外: %s", e.what());
        }
      });
    }
    StartFastSamLoop();
  }

  void StartFastSamLoop()
  {
    if (fastsam_all_enabled_ &&
        !fastsam_loop_started_.exchange(true, std::memory_order_acq_rel)) {
      fastsam_thread_ = std::thread([this] {FastSamLoop();});
    }
    if (fastsam_refine_target_ && compute_grasp_in_node_ &&
        !fastsam_refine_started_.exchange(true, std::memory_order_acq_rel)) {
      fastsam_refine_thread_ = std::thread([this] {FastSamRefineLoop();});
    }
  }

  // Non-blocking Core-2 FastSAM refinement of the top-ranked detection ROI (3-5 Hz).
  // Runs completely off the YOLO inference path so detection FPS stays locked at full speed.
  void FastSamRefineLoop()
  {
    auto next_run = std::chrono::steady_clock::now();
    uint64_t last_seq = 0;
    while (!stop_.load(std::memory_order_acquire)) {
      const auto now = std::chrono::steady_clock::now();
      if (now < next_run) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      const bool has_sub =
        pub_annotated_->get_subscription_count() > 0 ||
        pub_grasp_->get_subscription_count() > 0 ||
        pub_detections_->get_subscription_count() > 0 ||
        pub_target_->get_subscription_count() > 0;
      if (!has_sub) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }
      cv::Mat frame;
      YoloBox top_box{};
      bool have_box = false;
      uint64_t seq = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!latest_.empty() && !boxes_.empty()) {
          frame = latest_;
          top_box = boxes_.front();
          have_box = true;
          seq = latest_seq_;
        }
      }
      if (!have_box || frame.empty() || seq == last_seq) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        continue;
      }
      const int x0 = std::clamp(static_cast<int>(top_box.x0), 0, frame.cols);
      const int y0 = std::clamp(static_cast<int>(top_box.y0), 0, frame.rows);
      const int x1 = std::clamp(static_cast<int>(top_box.x1), 0, frame.cols);
      const int y1 = std::clamp(static_cast<int>(top_box.y1), 0, frame.rows);
      const cv::Rect roi(x0, y0, std::max(0, x1 - x0), std::max(0, y1 - y0));
      if (roi.width < 12 || roi.height < 12) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        continue;
      }
      last_seq = seq;
      next_run = now +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(fastsam_refine_interval_s_));
      try {
        cv::Mat mask;
        bool seg_ok = false;
        {
          std::lock_guard<std::mutex> fslock(fastsam_mutex_);
          seg_ok = fastsam_->SegmentBestMask(frame, roi, mask);
        }
        if (seg_ok && mask.cols >= roi.x + roi.width && mask.rows >= roi.y + roi.height) {
          GraspTarget refined{};
          if (ExtractBestGraspFromMask(
                mask(roi), roi.x, roi.y, static_cast<float>(roi.area()), refined)) {
            std::lock_guard<std::mutex> rlock(refined_grasp_mutex_);
            refined_grasp_ = refined;
            refined_grasp_box_ = top_box;
            refined_grasp_at_ = std::chrono::steady_clock::now();
            has_refined_grasp_ = true;
          }
        }
      } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 5000,
          "FastSAM 非同期把持精密化に失敗: %s", e.what());
      }
    }
  }

  void FastSamLoop()
  {
    auto next_run = std::chrono::steady_clock::now();
    uint64_t last_seq = 0;
    bool failure_logged = false;
    while (!stop_.load(std::memory_order_acquire)) {
      const auto now = std::chrono::steady_clock::now();
      if (now < next_run) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      const bool has_sub =
        pub_annotated_->get_subscription_count() > 0 ||
        pub_grasp_->get_subscription_count() > 0 ||
        pub_detections_->get_subscription_count() > 0 ||
        pub_target_->get_subscription_count() > 0;
      if (!has_sub) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }
      cv::Mat frame;
      uint64_t seq = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!latest_.empty()) {
          frame = latest_;
          seq = latest_seq_;
        }
      }
      if (frame.empty() || seq == last_seq) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      last_seq = seq;
      next_run = now +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(fastsam_all_interval_s_));
      std::vector<FastSamBox> raw;
      bool ok = false;
      try {
        std::lock_guard<std::mutex> fslock(fastsam_mutex_);
        ok = fastsam_->DetectBoxes(frame, fastsam_all_conf_, raw);
      } catch (const std::exception & e) {
        if (!failure_logged) {
          failure_logged = true;
          RCLCPP_WARN(node_->get_logger(), "FastSAM 全物体検出に失敗: %s", e.what());
        }
      }
      if (!ok) {
        continue;
      }
      const double frame_area =
        static_cast<double>(frame.cols) * static_cast<double>(frame.rows);
      const float min_w = static_cast<float>(frame.cols) * 0.02F;
      const float min_h = static_cast<float>(frame.rows) * 0.02F;
      std::vector<FastSamBox> filtered;
      filtered.reserve(std::min<size_t>(raw.size(), 16));
      for (const auto & b : raw) {
        if (!std::isfinite(b.x0) || !std::isfinite(b.y0) ||
            !std::isfinite(b.x1) || !std::isfinite(b.y1) ||
            !std::isfinite(b.score)) {
          continue;
        }
        const float x0 = std::clamp(b.x0, 0.0F, static_cast<float>(frame.cols));
        const float y0 = std::clamp(b.y0, 0.0F, static_cast<float>(frame.rows));
        const float x1 = std::clamp(b.x1, 0.0F, static_cast<float>(frame.cols));
        const float y1 = std::clamp(b.y1, 0.0F, static_cast<float>(frame.rows));
        const float w = x1 - x0;
        const float h = y1 - y0;
        if (w < min_w || h < min_h) {
          continue;
        }
        const double ratio = static_cast<double>(w) * static_cast<double>(h) / frame_area;
        if (ratio < fastsam_min_area_ratio_ || ratio > fastsam_max_area_ratio_) {
          continue;
        }
        BackgroundBoxFilterConfig fs_bg_cfg{};
        fs_bg_cfg.max_area_ratio = fastsam_max_area_ratio_;
        fs_bg_cfg.max_side_ratio = 0.85F;
        fs_bg_cfg.border_touch_max_area = 0.22F;
        if (IsBackgroundOrFrameBox(x0, y0, x1, y1, -1, frame.cols, frame.rows, fs_bg_cfg)) {
          continue;
        }
        if (IsSpecularHighlightBox(frame, x0, y0, x1, y1)) {
          continue;
        }
        filtered.push_back({x0, y0, x1, y1, b.score});
        if (filtered.size() >= 24) {
          break;
        }
      }
      SuppressNestedDuplicates(filtered, 0.45F, 0.80F);
      std::vector<TrackInputBox> fs_inputs;
      fs_inputs.reserve(filtered.size());
      for (const auto & f : filtered) {
        fs_inputs.push_back({f.x0, f.y0, f.x1, f.y1, f.score, -1});
      }
      const auto fs_tracked = fastsam_tracker_.Update(fs_inputs);
      std::vector<FastSamBox> stable;
      stable.reserve(std::min<size_t>(fs_tracked.size(), 16));
      for (const auto & t : fs_tracked) {
        stable.push_back({t.x0, t.y0, t.x1, t.y1, t.score});
        if (stable.size() >= 16) {
          break;
        }
      }
      {
        std::lock_guard<std::mutex> lock(fastsam_boxes_mutex_);
        fastsam_boxes_ = std::move(stable);
        fastsam_boxes_at_ = std::chrono::steady_clock::now();
      }
    }
  }

  void AppendFastSamBoxes(std::vector<YoloBox> & boxes)
  {
    if (!fastsam_all_enabled_) {
      return;
    }
    std::lock_guard<std::mutex> lock(fastsam_boxes_mutex_);
    if (fastsam_boxes_.empty()) {
      return;
    }
    const auto age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - fastsam_boxes_at_).count();
    if (age > 2.0) {
      return;
    }
    for (const auto & fb : fastsam_boxes_) {
      bool duplicate = false;
      for (const auto & b : boxes) {
        const float ix0 = std::max(b.x0, fb.x0);
        const float iy0 = std::max(b.y0, fb.y0);
        const float ix1 = std::min(b.x1, fb.x1);
        const float iy1 = std::min(b.y1, fb.y1);
        const float inter = std::max(0.0F, ix1 - ix0) * std::max(0.0F, iy1 - iy0);
        const float area_a = std::max(0.0F, b.x1 - b.x0) * std::max(0.0F, b.y1 - b.y0);
        const float area_b = std::max(0.0F, fb.x1 - fb.x0) * std::max(0.0F, fb.y1 - fb.y0);
        const float total = area_a + area_b - inter;
        const float iou = total > 1e-6F ? inter / total : 0.0F;
        // Drop sub-parts (e.g. LCD screen on remote, sticker on box) mostly inside a YOLO box,
        // while keeping distinct adjacent objects that merely overlap at the edge.
        const float contained_ratio = area_b > 1e-6F ? inter / area_b : 0.0F;
        if (iou > 0.35F || contained_ratio > 0.80F) {
          duplicate = true;
          break;
        }
      }
      if (!duplicate) {
        boxes.push_back({fb.x0, fb.y0, fb.x1, fb.y1, fb.score, -1});
      }
    }
    std::sort(
      boxes.begin(), boxes.end(),
      [](const YoloBox & a, const YoloBox & b) {
        const bool af = std::isfinite(a.score);
        const bool bf = std::isfinite(b.score);
        if (af != bf) {
          return af;
        }
        return a.score > b.score;
      });
  }

  void RequestStop()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_.store(true, std::memory_order_release);
    }
    cond_.notify_all();
    stop_cv_.notify_all();
  }

  void Stop()
  {
    if (stopped_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    RequestStop();
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (publish_thread_.joinable()) {
      publish_thread_.join();
    }
    if (fastsam_thread_.joinable()) {
      fastsam_thread_.join();
    }
    if (fastsam_refine_thread_.joinable()) {
      fastsam_refine_thread_.join();
    }
    for (auto & th : infer_workers_) {
      if (th.joinable()) {
        th.join();
      }
    }
    infer_workers_.clear();
    capture_.release();
  }

  void Run()
  {
    const size_t n_workers = detector_.worker_count();
    // In dual-scale mode each frame runs across 2 NPU cores in parallel (~18 ms),
    // so 1 coordinator thread sustains 30+ FPS with zero worker contention or out-of-order drops.
    const size_t n_loops =
      (dual_scale_enabled_.load(std::memory_order_relaxed) && n_workers >= 2) ? 1 : n_workers;
    std::vector<std::thread> infer_workers;
    infer_workers.reserve(n_loops);
    for (size_t w = 0; w < n_loops; ++w) {
      infer_workers.emplace_back([this, w] {InferLoop(w);});
    }

    StartFastSamLoop();
    std::thread publish;
    if (!topic_input_ && output_period_ > 0.0) {
      publish = std::thread([this] {PublishLoop();});
    }
    if (topic_input_) {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node_);
      executor.spin();
    } else {
      // Spin ROS executor on a background thread so services (e.g. /grasp_once) stay responsive.
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node_);
      std::thread spin_thread([&executor] {executor.spin();});
      try {
        CaptureLoop();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "カメラキャプチャループで例外: %s", e.what());
      }
      executor.cancel();
      if (spin_thread.joinable()) {
        spin_thread.join();
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_.store(true, std::memory_order_release);
    }
    cond_.notify_all();
    stop_cv_.notify_all();
    if (publish.joinable()) {
      publish.join();
    }
    if (fastsam_thread_.joinable()) {
      fastsam_thread_.join();
    }
    if (fastsam_refine_thread_.joinable()) {
      fastsam_refine_thread_.join();
    }
    for (auto & th : infer_workers) {
      if (th.joinable()) {
        th.join();
      }
    }
    capture_.release();
  }

  // One-shot grasp service (FastSAM preferred, contour fallback).
  void OnGraspOnce(std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    cv::Mat frame;
    std::vector<YoloBox> boxes;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (latest_.empty()) {
        res->success = false;
        res->message = "no frame available";
        return;
      }
      frame = latest_;
      boxes = boxes_;
    }

    cv::Rect roi(frame.cols / 4, frame.rows / 4, frame.cols / 2, frame.rows / 2);
    if (!boxes.empty()) {
      const auto & b = boxes.front();
      if (std::isfinite(b.x0) && std::isfinite(b.y0) &&
          std::isfinite(b.x1) && std::isfinite(b.y1))
      {
        const int x0 = std::clamp(static_cast<int>(b.x0), 0, frame.cols);
        const int y0 = std::clamp(static_cast<int>(b.y0), 0, frame.rows);
        const int x1 = std::clamp(static_cast<int>(b.x1), 0, frame.cols);
        const int y1 = std::clamp(static_cast<int>(b.y1), 0, frame.rows);
        roi = cv::Rect(x0, y0, std::max(0, x1 - x0), std::max(0, y1 - y0));
      } else {
        roi = cv::Rect();
      }
    }

    GraspTarget target{};
    bool ok = false;
    std::string mode = "contour";
    if (roi.width <= 0 || roi.height <= 0) {
      res->success = false;
      res->message = "empty roi";
      return;
    }

    try {
      if (fastsam_ && fastsam_->ok()) {
        cv::Mat mask;
        bool seg_ok = false;
        {
          std::lock_guard<std::mutex> fslock(fastsam_mutex_);
          seg_ok = fastsam_->SegmentBestMask(frame, roi, mask);
        }
        if (seg_ok &&
            mask.cols >= roi.x + roi.width && mask.rows >= roi.y + roi.height) {
          const cv::Mat sub = mask(roi);
          ok = ExtractBestGraspFromMask(
            sub, roi.x, roi.y, static_cast<float>(roi.area()), target);
          if (ok) {
            mode = "fastsam";
          }
        }
      }
      if (!ok) {
        YoloBox roi_box{
          static_cast<float>(roi.x), static_cast<float>(roi.y),
          static_cast<float>(roi.x + roi.width), static_cast<float>(roi.y + roi.height),
          1.0F, boxes.empty() ? -1 : boxes.front().class_id};
        ok = ComputeGrasp(frame, roi_box, target);
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node_->get_logger(), "OnGraspOnce failed: %s", e.what());
      res->success = false;
      res->message = std::string("grasp error: ") + e.what();
      return;
    }

    if (!ok) {
      res->success = false;
      res->message = "grasp contour not found";
      return;
    }
    char msg[160];
    std::snprintf(
      msg, sizeof(msg), "mode=%s cx=%.1f cy=%.1f angle_deg=%.1f width_px=%.1f",
      mode.c_str(), target.center.x, target.center.y, target.angle_deg, target.size.width);
    res->success = true;
    res->message = msg;
  }

  void PublishLoop()
  {
    uint64_t published_seq = 0;
    bool has_published = false;
    while (!stop_.load(std::memory_order_acquire)) {
      cv::Mat frame;
      rclcpp::Time frame_stamp;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        // Publish as soon as a fresh frame lands instead of waiting for the next fixed tick;
        // fixed-period waits added up to one output period of avoidable display latency.
        stop_cv_.wait(lock, [this, &published_seq, &has_published] {
          return stop_.load(std::memory_order_acquire) ||
                 (!latest_.empty() && (!has_published || latest_seq_ != published_seq));
        });
        if (stop_.load(std::memory_order_acquire)) {
          break;
        }
        if (latest_.empty()) {
          continue;
        }
        // Shallow copy via cv::Mat refcount avoids 921 KB/frame clone.
        frame = latest_;
        frame_stamp = latest_stamp_;
        published_seq = latest_seq_;
        has_published = true;
      }
      try {
        ComposeAndPublishVisual(frame, frame_stamp);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "配信ループで例外: %s", e.what());
      }
    }
  }

  void OnImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    try {
      cv::Mat bgr = BgrFromImageMsg(*msg);
      if (bgr.empty() || bgr.type() != CV_8UC3) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 5000,
          "非 BGR (CV_8UC3) 画像を捨てます: encoding=%s type=%d",
          msg->encoding.c_str(), bgr.type());
        return;
      }
      const rclcpp::Time stamp(msg->header.stamp);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = std::move(bgr);
        latest_stamp_ = stamp;
        ++latest_seq_;
        has_frame_ = true;
      }
      cond_.notify_one();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node_->get_logger(), "画像を捨てます: %s", e.what());
    }
  }

private:
  bool OpenCapture()
  {
    const bool numeric = !device_.empty() &&
      device_.find_first_not_of("0123456789") == std::string::npos;
    try {
      if (numeric) {
        capture_.open(std::stoi(device_), cv::CAP_V4L2);
      } else {
        capture_.open(device_, cv::CAP_V4L2);
      }
    } catch (const std::exception &) {
      return false;
    }
    if (!capture_.isOpened()) {
      return false;
    }
    // Prefer uncompressed YUYV at <=640x480 for zero JPEG artifacts (sharper small objects
    // and grasp contours) and lower CPU decode cost; use MJPG for higher resolutions or fallback.
    const bool prefer_yuyv = (capture_width_ <= 640 && capture_height_ <= 480);
    if (prefer_yuyv) {
      capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'));
      capture_.set(cv::CAP_PROP_FRAME_WIDTH, capture_width_);
      capture_.set(cv::CAP_PROP_FRAME_HEIGHT, capture_height_);
      capture_.set(cv::CAP_PROP_FPS, 30);
      const double actual_fps = capture_.get(cv::CAP_PROP_FPS);
      if (actual_fps > 0.0 && actual_fps < 20.0) {
        capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        capture_.set(cv::CAP_PROP_FRAME_WIDTH, capture_width_);
        capture_.set(cv::CAP_PROP_FRAME_HEIGHT, capture_height_);
        capture_.set(cv::CAP_PROP_FPS, 30);
      }
    } else {
      capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
      capture_.set(cv::CAP_PROP_FRAME_WIDTH, capture_width_);
      capture_.set(cv::CAP_PROP_FRAME_HEIGHT, capture_height_);
      capture_.set(cv::CAP_PROP_FPS, 30);
    }
    capture_.set(cv::CAP_PROP_BUFFERSIZE, 2);
    V4l2CameraConfig cfg_copy;
    {
      std::lock_guard<std::mutex> lock(camera_cfg_mutex_);
      cfg_copy = camera_cfg_;
    }
    ApplyV4l2CameraControls(device_, cfg_copy, node_->get_logger());
    return true;
  }

  rcl_interfaces::msg::SetParametersResult OnSetParameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;

    bool has_conf = false;
    float next_conf = 0.0F;
    bool has_iou = false;
    float next_iou = 0.0F;
    bool has_zoom = false;
    float next_zoom = 0.0F;
    bool has_dual = false;
    bool next_dual = false;
    bool has_dual_zoom = false;
    float next_dual_zoom = 0.0F;
    bool camera_changed = false;
    V4l2CameraConfig next_cam;
    {
      std::lock_guard<std::mutex> lock(camera_cfg_mutex_);
      next_cam = camera_cfg_;
    }

    for (const auto & p : params) {
      const std::string & name = p.get_name();
      if (name == "conf" && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        const double v = p.as_double();
        if (!std::isfinite(v) || v < 0.0 || v > 1.0) {
          res.successful = false;
          res.reason = "conf must be in [0.0, 1.0]";
          return res;
        }
        has_conf = true;
        next_conf = static_cast<float>(v);
      } else if (name == "iou" && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        const double v = p.as_double();
        if (!std::isfinite(v) || v < 0.0 || v > 1.0) {
          res.successful = false;
          res.reason = "iou must be in [0.0, 1.0]";
          return res;
        }
        has_iou = true;
        next_iou = static_cast<float>(v);
      } else if (name == "roi_zoom_ratio" && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        const double v = p.as_double();
        if (!std::isfinite(v) || v < 0.35 || v > 1.0) {
          res.successful = false;
          res.reason = "roi_zoom_ratio must be in [0.35, 1.0]";
          return res;
        }
        has_zoom = true;
        next_zoom = static_cast<float>(v);
      } else if (name == "dual_scale_enabled" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
        has_dual = true;
        next_dual = p.as_bool();
      } else if (name == "dual_scale_zoom" && p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        const double v = p.as_double();
        if (!std::isfinite(v) || v < 0.35 || v > 0.90) {
          res.successful = false;
          res.reason = "dual_scale_zoom must be in [0.35, 0.90]";
          return res;
        }
        has_dual_zoom = true;
        next_dual_zoom = static_cast<float>(v);
      } else if (name == "camera_dynamic_fps" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
        next_cam.dynamic_fps = p.as_bool();
        camera_changed = true;
      } else if (name == "camera_power_line_hz" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        const int64_t v = p.as_int();
        if (!ValidPowerLineHz(v)) {
          res.successful = false;
          res.reason = "camera_power_line_hz must be 0, 50, or 60";
          return res;
        }
        next_cam.power_line_hz = static_cast<int>(v);
        camera_changed = true;
      } else if (name == "camera_exposure" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        const int64_t v = p.as_int();
        if (!ValidExposure(v)) {
          res.successful = false;
          res.reason = "camera_exposure must be -1 or >= 1";
          return res;
        }
        next_cam.exposure = static_cast<int>(v);
        camera_changed = true;
      } else if (name == "camera_wb_temp" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        const int64_t v = p.as_int();
        if (!ValidWbTemp(v)) {
          res.successful = false;
          res.reason = "camera_wb_temp must be -1 or in [2800, 6500]";
          return res;
        }
        next_cam.wb_temp = static_cast<int>(v);
        camera_changed = true;
      } else if (name == "camera_backlight_comp" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        const int64_t v = p.as_int();
        if (!ValidBacklightComp(v)) {
          res.successful = false;
          res.reason = "camera_backlight_comp must be -1 or in [0, 160]";
          return res;
        }
        next_cam.backlight_comp = static_cast<int>(v);
        camera_changed = true;
      } else if (name == "camera_sharpness" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        const int64_t v = p.as_int();
        if (!ValidSharpness(v)) {
          res.successful = false;
          res.reason = "camera_sharpness must be -1 or in [0, 6]";
          return res;
        }
        next_cam.sharpness = static_cast<int>(v);
        camera_changed = true;
      } else if (name == "camera_contrast" && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        const int64_t v = p.as_int();
        if (!ValidContrast(v)) {
          res.successful = false;
          res.reason = "camera_contrast must be -1 or in [0, 64]";
          return res;
        }
        next_cam.contrast = static_cast<int>(v);
        camera_changed = true;
      } else if (name == "auto_low_light_enhance" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
        auto_low_light_enhance_.store(p.as_bool(), std::memory_order_relaxed);
      }
    }

    if (has_conf) {
      conf_.store(next_conf, std::memory_order_relaxed);
      std::lock_guard<std::mutex> tlock(tracker_mutex_);
      tracker_.SetHighScoreThreshold(next_conf);
    }
    if (has_iou) {
      iou_.store(next_iou, std::memory_order_relaxed);
    }
    if (has_zoom) {
      roi_zoom_ratio_.store(next_zoom, std::memory_order_relaxed);
    }
    if (has_dual) {
      dual_scale_enabled_.store(next_dual, std::memory_order_relaxed);
    }
    if (has_dual_zoom) {
      dual_scale_zoom_.store(next_dual_zoom, std::memory_order_relaxed);
    }
    if (camera_changed) {
      {
        std::lock_guard<std::mutex> lock(camera_cfg_mutex_);
        camera_cfg_ = next_cam;
      }
      if (!topic_input_) {
        ApplyV4l2CameraControls(device_, next_cam, node_->get_logger());
      }
    }
    return res;
  }

  static TrackerConfig MakeTrackerConfig(
    int min_hits, int max_missed, float conf, int max_emit_missed = -1)
  {
    TrackerConfig cfg{};
    cfg.min_hits = std::max(1, min_hits);
    cfg.max_missed = std::max(0, max_missed);
    cfg.max_emit_missed = (max_emit_missed < 0) ? -1 : max_emit_missed;
    if (std::isfinite(conf) && conf > 0.0F) {
      cfg.high_score_thres = std::min(cfg.high_score_thres, conf);
    }
    return cfg;
  }

  static std::vector<std::string> LoadLabels(const std::string & path)
  {
    std::vector<std::string> labels;
    if (path.empty()) {
      return labels;
    }
    std::ifstream file(path);
    if (!file.is_open()) {
      return labels;
    }
    std::string text;
    while (std::getline(file, text)) {
      while (!text.empty() && (text.back() == '\n' || text.back() == '\r')) {
        text.pop_back();
      }
      if (!text.empty()) {
        labels.push_back(text);
      }
    }
    return labels;
  }

  void CaptureLoop()
  {
    int read_failures = 0;
    auto last_retrieve = std::chrono::steady_clock::time_point{};
    bool has_latest_frame = false;
    while (rclcpp::ok() && !stop_.load(std::memory_order_acquire)) {
      if (!capture_.isOpened()) {
        if (!OpenCapture()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        continue;
      }
      // Grab first without decoding MJPG so skipped frames cost ~0 CPU while keeping V4L2 ring fresh.
      if (!capture_.grab()) {
        if (++read_failures >= 50) {
          RCLCPP_WARN(node_->get_logger(), "カメラ取得失敗が続いたため再接続します: %s",
            device_.c_str());
          capture_.release();
          {
            std::lock_guard<std::mutex> tlock(tracker_mutex_);
            tracker_.Reset();
          }
          {
            std::lock_guard<std::mutex> dlock(mutex_);
            boxes_.clear();
            grasps_.clear();
            valid_.clear();
            has_boxes_stamp_ = false;
          }
          {
            std::lock_guard<std::mutex> flock(filter_mutex_);
            center_filter_.Reset();
          }
          last_det_count_.store(0, std::memory_order_relaxed);
          read_failures = 0;
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        } else {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        continue;
      }
      read_failures = 0;
      const auto now_cap = std::chrono::steady_clock::now();
      const bool visual_active =
        pub_annotated_->get_subscription_count() > 0 ||
        pub_grasp_->get_subscription_count() > 0;
      const bool det_active =
        pub_detections_->get_subscription_count() > 0 ||
        pub_target_->get_subscription_count() > 0;
      // Adaptive NPU dispatch rate:
      // - visual_active: full output_fps (aligned 1:1 with display_fps to avoid phase drops)
      // - det_active with recent target (<2s): up to 15 Hz full precision
      // - det_active idle patrol (>2s zero detections): 8 Hz to avoid NPU/DDR saturation
      // - no subscribers: 0 Hz NPU (latest_ still refreshed at 4 Hz for /grasp_once)
      const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now_cap.time_since_epoch()).count();
      const bool recent_target =
        last_det_count_.load(std::memory_order_relaxed) > 0 ||
        (now_ns - last_nonzero_det_ns_.load(std::memory_order_relaxed)) < 2000000000LL;
      double min_infer_period = output_period_;
      if (!visual_active) {
        min_infer_period = recent_target
          ? std::max(output_period_, 1.0 / 15.0)
          : std::max(output_period_, 1.0 / 8.0);
      }
      const bool dispatch_infer = (visual_active || det_active) && (
        min_infer_period <= 0.0 ||
        std::chrono::duration<double>(now_cap - last_infer_dispatch_).count() >=
        min_infer_period * 0.95);

      const double since_retrieve = (last_retrieve.time_since_epoch().count() > 0)
        ? std::chrono::duration<double>(now_cap - last_retrieve).count()
        : 1e9;
      bool need_retrieve = !has_latest_frame || dispatch_infer;
      // Always keep latest_ fresh at >=1 Hz when completely idle for on-demand /grasp_once.
      if (!need_retrieve) {
        if (output_period_ > 0.0) {
          const double visual_period = (display_period_ > 0.0) ? display_period_ : output_period_;
          if (visual_active && since_retrieve >= visual_period * 0.90) {
            need_retrieve = true;
          } else if (since_retrieve >= 1.0) {
            need_retrieve = true;
          }
        } else {
          const double since_publish =
            std::chrono::duration<double>(now_cap - last_publish_).count();
          if (display_period_ <= 0.0 || since_publish >= display_period_) {
            need_retrieve = true;
          }
        }
      }
      if (!need_retrieve) {
        continue;
      }

      cv::Mat frame;
      if (!capture_.retrieve(frame) || frame.empty()) {
        if (++read_failures >= 50) {
          RCLCPP_WARN(node_->get_logger(), "カメラデコード失敗が続いたため再接続します: %s",
            device_.c_str());
          capture_.release();
          {
            std::lock_guard<std::mutex> tlock(tracker_mutex_);
            tracker_.Reset();
          }
          {
            std::lock_guard<std::mutex> dlock(mutex_);
            boxes_.clear();
            grasps_.clear();
            valid_.clear();
            has_boxes_stamp_ = false;
          }
          {
            std::lock_guard<std::mutex> flock(filter_mutex_);
            center_filter_.Reset();
          }
          last_det_count_.store(0, std::memory_order_relaxed);
          read_failures = 0;
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        continue;
      }
      last_retrieve = now_cap;
      has_latest_frame = true;

      // Reconstruct the actual V4L2 capture time from the driver buffer timestamp
      // so queue latency is visible in message stamps and cannot hide frame age.
      double capture_age_s = 0.0;
      const double pos_ms = capture_.get(cv::CAP_PROP_POS_MSEC);
      if (pos_ms > 0.0) {
        const double mono_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
        const double candidate = (mono_ms - pos_ms) / 1000.0;
        if (candidate >= 0.0 && candidate <= 0.5) {
          capture_age_s = candidate;
        }
      }
      const rclcpp::Time now_stamp = node_->now();
      const rclcpp::Duration capture_age = rclcpp::Duration::from_seconds(capture_age_s);
      const rclcpp::Time frame_stamp =
        now_stamp.nanoseconds() > capture_age.nanoseconds() ? now_stamp - capture_age : now_stamp;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = frame;
        latest_stamp_ = frame_stamp;
        ++latest_seq_;
        if (dispatch_infer) {
          has_frame_ = true;
        }
      }
      stop_cv_.notify_one();
      if (dispatch_infer) {
        last_infer_dispatch_ = now_cap;
        cond_.notify_one();
      }

      if (output_period_ > 0.0) {
        continue;
      }

      const auto now = std::chrono::steady_clock::now();
      const double since_publish =
        std::chrono::duration<double>(now - last_publish_).count();
      if (display_period_ > 0.0 && since_publish < display_period_) {
        continue;
      }
      last_publish_ = now;
      ComposeAndPublish(frame, frame_stamp);
      ++frames_;
      if (frames_ % 60 == 0) {
        size_t det_count = 0;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          det_count = boxes_.size();
        }
        RCLCPP_INFO(node_->get_logger(), "表示 %d フレーム  推論 %.1f ms  検出 %zu", frames_,
          detector_.last_infer_ms(), det_count);
      }
    }
  }

  std::vector<YoloBox> ApplyTrackingLocked(const std::vector<YoloBox> & raw_boxes)
  {
    if (!tracker_enabled_) {
      return raw_boxes;
    }
    std::vector<TrackInputBox> inputs;
    inputs.reserve(raw_boxes.size());
    for (const auto & b : raw_boxes) {
      inputs.push_back({b.x0, b.y0, b.x1, b.y1, b.score, b.class_id});
    }
    const auto tracked = tracker_.Update(inputs);
    std::vector<YoloBox> out;
    out.reserve(tracked.size());
    for (const auto & t : tracked) {
      out.push_back({t.x0, t.y0, t.x1, t.y1, t.score, t.class_id});
    }
    return out;
  }

  void InferLoop(size_t worker_idx)
  {
    while (!stop_.load(std::memory_order_acquire)) {
      cv::Mat frame;
      rclcpp::Time stamp;
      uint64_t seq = 0;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cond_.wait(lock, [this] {return has_frame_ || stop_.load(std::memory_order_acquire);});
        if (stop_.load(std::memory_order_acquire)) {
          break;
        }
        frame = latest_;
        stamp = latest_stamp_;
        seq = latest_seq_;
        has_frame_ = false;
      }
      try {
        const float cur_conf = conf_.load(std::memory_order_relaxed);
        // Feed ByteTrack Stage-2 low-confidence candidates (down to max(0.15, 0.55*conf))
        // so occluded/blurred tracks stay locked and multi-scale WBF can promote confirmed small objects,
        // while ByteTrack still blocks noisy low-score detections from spawning new tracks.
        const float detect_conf = tracker_enabled_
          ? std::min(cur_conf, std::max(0.15F, cur_conf * 0.55F))
          : cur_conf;
        const float cur_iou = iou_.load(std::memory_order_relaxed);
        const float cur_zoom = roi_zoom_ratio_.load(std::memory_order_relaxed);

        // Adaptive low-light / low-contrast enhancement (bypassed with zero copy on well-lit frames).
        thread_local cv::Mat enhanced_buf;
        LowLightConfig ll_cfg{};
        ll_cfg.enabled = auto_low_light_enhance_.load(std::memory_order_relaxed);
        const cv::Mat & infer_frame =
          EnhanceLowLightIfNeeded(frame, enhanced_buf, ll_cfg) ? enhanced_buf : frame;

        std::vector<YoloBox> raw_boxes;
        if (cur_zoom < 0.999F && infer_frame.cols >= 64 && infer_frame.rows >= 64) {
          const int roi_w = std::clamp(
            static_cast<int>(std::lround(infer_frame.cols * cur_zoom)), 32, infer_frame.cols);
          const int roi_h = std::clamp(
            static_cast<int>(std::lround(infer_frame.rows * cur_zoom)), 32, infer_frame.rows);
          const int roi_x = (infer_frame.cols - roi_w) / 2;
          const int roi_y = (infer_frame.rows - roi_h) / 2;
          // Clone to guarantee contiguous buffer for RGA hardware resize.
          cv::Mat cropped = infer_frame(cv::Rect(roi_x, roi_y, roi_w, roi_h)).clone();
          raw_boxes = detector_.DetectOnWorker(worker_idx, cropped, detect_conf, cur_iou);
          for (auto & b : raw_boxes) {
            b.x0 += static_cast<float>(roi_x);
            b.x1 += static_cast<float>(roi_x);
            b.y0 += static_cast<float>(roi_y);
            b.y1 += static_cast<float>(roi_y);
          }
        } else if (worker_idx == 0 &&
                   dual_scale_enabled_.load(std::memory_order_relaxed) &&
                   detector_.worker_count() >= 2) {
          raw_boxes = detector_.DetectDualScale(
            worker_idx, worker_idx + 1, infer_frame, detect_conf, cur_iou,
            dual_scale_zoom_.load(std::memory_order_relaxed));
        } else {
          raw_boxes = detector_.DetectOnWorker(worker_idx, infer_frame, detect_conf, cur_iou);
        }
        // Drop full-frame, frame-spanning edge bars, border-hugging background regions,
        // and huge table/bed surfaces before tracking.
        BackgroundBoxFilterConfig yolo_bg_cfg{};
        yolo_bg_cfg.max_area_ratio = 0.62F;
        yolo_bg_cfg.max_side_ratio = 0.85F;
        yolo_bg_cfg.border_touch_max_area = 0.22F;
        yolo_bg_cfg.bg_surface_max_area = 0.35F;
        FilterBackgroundBoxes(raw_boxes, infer_frame.cols, infer_frame.rows, yolo_bg_cfg);
        // Serialize sequence check and tracker update so slower NPU workers cannot corrupt tracker state.
        std::vector<YoloBox> boxes;
        {
          std::lock_guard<std::mutex> tlock(tracker_mutex_);
          if (seq < last_tracked_seq_) {
            continue;
          }
          last_tracked_seq_ = seq;
          boxes = ApplyTrackingLocked(raw_boxes);
        }
        AppendFastSamBoxes(boxes);

        // Compute grasp geometry when enabled and any consumer is listening (capped to top-3 boxes).
        // Top-0 prefers fresh async Core-2 FastSAM mask refinement and passes through periodic angle smoothing.
        const bool need_grasp = compute_grasp_in_node_ && (
          pub_grasp_->get_subscription_count() > 0 ||
          pub_target_->get_subscription_count() > 0 ||
          pub_annotated_->get_subscription_count() > 0 ||
          pub_detections_->get_subscription_count() > 0);
        std::vector<GraspTarget> grasps(boxes.size());
        std::vector<char> valid(boxes.size(), 0);
        if (!boxes.empty()) {
          if (need_grasp) {
            constexpr size_t kMaxGraspCandidates = 8;
            const size_t limit = std::min(boxes.size(), kMaxGraspCandidates);
            for (size_t i = 0; i < limit; ++i) {
              if (i == 0 && fastsam_refine_target_) {
                std::lock_guard<std::mutex> rlock(refined_grasp_mutex_);
                if (has_refined_grasp_) {
                  const double age_s = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - refined_grasp_at_).count();
                  if (age_s <= 0.65 &&
                      refined_grasp_box_.class_id == boxes[0].class_id &&
                      CrossClassBoxIoU(refined_grasp_box_, boxes[0]) >= 0.55F) {
                    grasps[0] = refined_grasp_;
                    valid[0] = 1;
                  }
                }
              }
              if (!valid[i]) {
                valid[i] = ComputeGrasp(infer_frame, boxes[i], grasps[i]) ? 1 : 0;
              }
            }
            {
              std::lock_guard<std::mutex> glock(grasp_smoother_mutex_);
              multi_grasp_smoother_.SmoothAll(boxes, grasps, valid);
            }
          }
        } else if (need_grasp && class_agnostic_grasp_fallback_ && frame.cols >= 4 && frame.rows >= 4) {
          const cv::Rect center_rect(
            frame.cols / 4, frame.rows / 4, frame.cols / 2, frame.rows / 2);
          if (center_rect.empty()) {
            continue;
          }
          GraspTarget fallback{};
          bool found = false;
          if (fastsam_ && fastsam_->ok()) {
            cv::Mat mask;
            bool seg_ok = false;
            {
              std::lock_guard<std::mutex> fslock(fastsam_mutex_);
              seg_ok = fastsam_->SegmentBestMask(frame, center_rect, mask);
            }
            if (seg_ok &&
                mask.cols >= center_rect.x + center_rect.width &&
                mask.rows >= center_rect.y + center_rect.height) {
              found = ExtractBestGraspFromMask(
                mask(center_rect), center_rect.x, center_rect.y,
                static_cast<float>(center_rect.area()), fallback);
            }
          }
          YoloBox center_roi{};
          center_roi.x0 = static_cast<float>(center_rect.x);
          center_roi.y0 = static_cast<float>(center_rect.y);
          center_roi.x1 = static_cast<float>(center_rect.x + center_rect.width);
          center_roi.y1 = static_cast<float>(center_rect.y + center_rect.height);
          center_roi.score = found ? 0.80F : 0.50F;
          center_roi.class_id = -1;
          if (!found) {
            found = ComputeGrasp(frame, center_roi, fallback);
          }
          if (found) {
            const float half_w = std::max(8.0F, 0.5F * fallback.size.width);
            const float half_h = std::max(8.0F, 0.5F * fallback.size.height);
            center_roi.x0 = std::max(0.0F, fallback.center.x - half_w);
            center_roi.y0 = std::max(0.0F, fallback.center.y - half_h);
            center_roi.x1 = std::min(static_cast<float>(frame.cols), fallback.center.x + half_w);
            center_roi.y1 = std::min(static_cast<float>(frame.rows), fallback.center.y + half_h);
            boxes.push_back(center_roi);
            grasps.push_back(fallback);
            valid.push_back(1);
          }
        }
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (seq < last_committed_seq_.load(std::memory_order_relaxed)) {
            continue;
          }
          last_committed_seq_.store(seq, std::memory_order_release);
          boxes_ = boxes;
          grasps_ = grasps;
          valid_ = valid;
          boxes_stamp_ = stamp;
          has_boxes_stamp_ = true;
        }
        last_det_count_.store(boxes.size(), std::memory_order_relaxed);
        if (!boxes.empty()) {
          const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          last_nonzero_det_ns_.store(now_ns, std::memory_order_relaxed);
        }
        if (!topic_input_) {
          // Event-driven /detections publish right after inference completes so message stamp
          // matches the exact source frame and avoids stale/duplicate ticks from PublishLoop.
          PublishDetections(stamp, boxes, grasps, valid, frame.cols, frame.rows);
        } else {
          const auto now = std::chrono::steady_clock::now();
          const double seconds =
            std::chrono::duration<double>(now.time_since_epoch()).count();
          int count_for_log = 0;
          bool published = false;
          {
            std::lock_guard<std::mutex> plock(publish_mutex_);
            if (seq >= last_published_seq_ && publish_gate_.Ready(seconds)) {
              last_published_seq_ = seq;
              count_for_log = ++topic_frames_;
              PublishTopicResultsLocked(frame, stamp, seconds, boxes, grasps, valid);
              published = true;
            }
          }
          if (published && count_for_log % 60 == 0) {
            RCLCPP_INFO(node_->get_logger(),
              "トピック入力 %d フレーム  推論 %.1f ms  検出 %zu", count_for_log,
              detector_.last_infer_ms(), boxes.size());
          }
        }
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node_->get_logger(), "推論に失敗しました (フレームを捨てます): %s", e.what());
      }
    }
  }

  cv::Mat Compose(const cv::Mat & frame)
  {
    std::vector<YoloBox> boxes;
    std::vector<GraspTarget> grasps;
    std::vector<char> valid;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      boxes = boxes_;
      grasps = grasps_;
      valid = valid_;
    }
    return Compose(frame, boxes, grasps, valid);
  }

  cv::Mat Compose(
    const cv::Mat & frame, const std::vector<YoloBox> & boxes,
    const std::vector<GraspTarget> & grasps, const std::vector<char> & valid)
  {
    if (frame.empty()) {
      return cv::Mat();
    }
    cv::Mat canvas;
    float draw_scale = 1.0F;
    // Downscale before drawing so high-res (e.g. 1280x720) capture avoids full-res clone/draw overhead
    // and keeps overlay strokes/text crisp on the WebUI preview.
    if (annotated_width_ > 0 && frame.cols > annotated_width_) {
      draw_scale = static_cast<float>(annotated_width_) / static_cast<float>(frame.cols);
      const int out_h = std::max(1, static_cast<int>(std::lround(frame.rows * draw_scale)));
      cv::resize(frame, canvas, cv::Size(annotated_width_, out_h), 0.0, 0.0, cv::INTER_LINEAR);
    } else {
      canvas = frame.clone();
    }
    for (size_t i = 0; i < boxes.size(); ++i) {
      if (!std::isfinite(boxes[i].x0) || !std::isfinite(boxes[i].y0) ||
          !std::isfinite(boxes[i].x1) || !std::isfinite(boxes[i].y1)) {
        continue;
      }
      const bool is_target = i == 0;
      const cv::Scalar color = is_target
        ? cv::Scalar(0, 255, 0)
        : (boxes[i].class_id < 0 ? cv::Scalar(255, 200, 60) : cv::Scalar(200, 200, 200));
      const cv::Point p0(
        std::clamp(static_cast<int>(boxes[i].x0 * draw_scale), 0, canvas.cols - 1),
        std::clamp(static_cast<int>(boxes[i].y0 * draw_scale), 0, canvas.rows - 1));
      const cv::Point p1(
        std::clamp(static_cast<int>(boxes[i].x1 * draw_scale), 0, canvas.cols - 1),
        std::clamp(static_cast<int>(boxes[i].y1 * draw_scale), 0, canvas.rows - 1));
      cv::rectangle(canvas, p0, p1, color, is_target ? 2 : 1);
      const std::string label = LabelOf(boxes[i].class_id);
      char text[96];
      std::snprintf(text, sizeof(text), "%s %.2f", label.c_str(),
        std::isfinite(boxes[i].score) ? boxes[i].score : 0.0F);
      cv::putText(canvas, text, cv::Point(p0.x, std::max(12, p0.y - 4)),
        cv::FONT_HERSHEY_SIMPLEX, 0.4, color, 1);
      if (i >= valid.size() || i >= grasps.size() || !valid[i]) {
        continue;
      }
      if (!std::isfinite(grasps[i].center.x) || !std::isfinite(grasps[i].center.y) ||
          !std::isfinite(grasps[i].angle_deg) || !std::isfinite(grasps[i].size.width)) {
        continue;
      }
      cv::Point2f pts[4];
      grasps[i].rect.points(pts);
      bool pts_finite = true;
      for (int k = 0; k < 4; ++k) {
        if (!std::isfinite(pts[k].x) || !std::isfinite(pts[k].y)) {
          pts_finite = false;
          break;
        }
        pts[k].x *= draw_scale;
        pts[k].y *= draw_scale;
      }
      if (pts_finite) {
        for (int k = 0; k < 4; ++k) {
          cv::line(canvas, pts[k], pts[(k + 1) % 4], cv::Scalar(0, 255, 255), 1);
        }
      }
      const cv::Point2f scaled_center(grasps[i].center.x * draw_scale, grasps[i].center.y * draw_scale);
      cv::circle(canvas, scaled_center, 3, cv::Scalar(0, 255, 255), -1);
      if (is_target) {
        char line[160];
        std::snprintf(line, sizeof(line), "TARGET %s (%.0f,%.0f) %.1fdeg",
          label.c_str(), grasps[i].center.x, grasps[i].center.y, grasps[i].angle_deg);
        cv::putText(canvas, line, cv::Point(6, std::max(12, canvas.rows - 8)),
          cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(0, 255, 255), 1);
      }
    }
    char header[96];
    std::snprintf(header, sizeof(header), "infer %.1f ms  det %zu  npu %zu",
      detector_.last_infer_ms(), boxes.size(), detector_.worker_count());
    cv::putText(canvas, header, cv::Point(6, 16), cv::FONT_HERSHEY_SIMPLEX, 0.45,
      cv::Scalar(255, 255, 255), 1);
    return canvas;
  }

  bool ReadyToDisplay(double now_s)
  {
    std::lock_guard<std::mutex> plock(publish_mutex_);
    return display_gate_.Ready(now_s);
  }

  void ComposeAndPublishVisual(const cv::Mat & frame, const rclcpp::Time & stamp)
  {
    if (pub_annotated_->get_subscription_count() == 0 &&
        pub_grasp_->get_subscription_count() == 0)
    {
      return;
    }
    const double now_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    if (!ReadyToDisplay(now_s)) {
      return;
    }
    std::vector<YoloBox> boxes;
    std::vector<GraspTarget> grasps;
    std::vector<char> valid;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      boxes = boxes_;
      grasps = grasps_;
      valid = valid_;
    }
    try {
      const cv::Mat canvas = Compose(frame, boxes, grasps, valid);
      Publish(canvas, stamp);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(node_->get_logger(), "描画画像の生成・配信に失敗しました: %s", e.what());
    }
  }

  void ComposeAndPublish(const cv::Mat & frame, const rclcpp::Time & stamp)
  {
    ComposeAndPublishVisual(frame, stamp);
    std::vector<YoloBox> boxes;
    std::vector<GraspTarget> grasps;
    std::vector<char> valid;
    rclcpp::Time det_stamp = stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      boxes = boxes_;
      grasps = grasps_;
      valid = valid_;
      if (has_boxes_stamp_) {
        det_stamp = boxes_stamp_;
      }
    }
    PublishDetections(det_stamp, boxes, grasps, valid, frame.cols, frame.rows);
  }

  void PublishTopicResultsLocked(
    const cv::Mat & frame, const rclcpp::Time & stamp, double now_s,
    const std::vector<YoloBox> & boxes, const std::vector<GraspTarget> & grasps,
    const std::vector<char> & valid)
  {
    PublishDetections(stamp, boxes, grasps, valid, frame.cols, frame.rows);
    if ((pub_annotated_->get_subscription_count() > 0 || pub_grasp_->get_subscription_count() > 0) &&
        display_gate_.Ready(now_s))
    {
      Publish(Compose(frame, boxes, grasps, valid), stamp);
    }
  }

  std::string LabelOf(int class_id) const
  {
    if (class_id < 0) {
      return "object";
    }
    if (static_cast<size_t>(class_id) < labels_.size()) {
      return labels_[static_cast<size_t>(class_id)];
    }
    return std::to_string(class_id);
  }

  void Publish(const cv::Mat & canvas, const rclcpp::Time & stamp)
  {
    if (canvas.empty()) {
      return;
    }
    cv::Mat out = canvas;
    if (annotated_width_ > 0 && canvas.cols > annotated_width_) {
      const double scale = static_cast<double>(annotated_width_) / canvas.cols;
      cv::resize(canvas, out,
        cv::Size(annotated_width_, std::max(1, static_cast<int>(canvas.rows * scale))));
    }
    auto message = std::make_unique<sensor_msgs::msg::Image>(ImageMsgFromBgr(out));
    message->header.stamp = stamp;
    message->header.frame_id = frame_id_;
    if (pub_grasp_->get_subscription_count() > 0) {
      pub_grasp_->publish(*message);
    }
    if (pub_annotated_->get_subscription_count() > 0) {
      pub_annotated_->publish(std::move(message));
    }
  }

  void PublishDetections(
    const rclcpp::Time & stamp, const std::vector<YoloBox> & boxes,
    const std::vector<GraspTarget> & grasps, const std::vector<char> & valid,
    int frame_width = 0, int frame_height = 0)
  {
    const bool want_det = pub_detections_->get_subscription_count() > 0;
    const bool want_target = pub_target_->get_subscription_count() > 0;
    if (!want_det && !want_target) {
      return;
    }
    // Normalize detection bbox coordinates into calibrated output space.
    // coord_width/coord_height default to 0 = identity (input image pixels);
    // a positive value maps to that calibrated space (e.g. 640x360) so high-res
    // optical capture preserves eye-in-hand camera intrinsics.
    const CoordScale coord_scale =
      ComputeCoordScale(coord_width_, coord_height_, frame_width, frame_height);
    const double sx = coord_scale.sx;
    const double sy = coord_scale.sy;
    static constexpr double kDegToRad = 3.141592653589793 / 180.0;
    vision_msgs::msg::Detection2DArray message;
    message.header.stamp = stamp;
    message.header.frame_id = frame_id_;
    message.detections.reserve(boxes.size());
    std::lock_guard<std::mutex> lock(filter_mutex_);
    for (size_t i = 0; i < boxes.size(); ++i) {
      DetectionIdentity identity;
      if (tracker_enabled_ || i > 0) {
        identity.class_id = boxes[i].class_id;
        identity.class_name = LabelOf(boxes[i].class_id);
        identity.score = boxes[i].score;
        identity.x0 = static_cast<double>(boxes[i].x0) * sx;
        identity.y0 = static_cast<double>(boxes[i].y0) * sy;
        identity.x1 = static_cast<double>(boxes[i].x1) * sx;
        identity.y1 = static_cast<double>(boxes[i].y1) * sy;
      } else {
        const SmoothedBox measured{static_cast<double>(boxes[i].x0) * sx,
                                   static_cast<double>(boxes[i].y0) * sy,
                                   static_cast<double>(boxes[i].x1) * sx,
                                   static_cast<double>(boxes[i].y1) * sy,
                                   static_cast<double>(boxes[i].score),
                                   boxes[i].class_id};
        const auto smooth = center_filter_.Update(measured);
        identity.class_id = smooth.class_id;
        identity.class_name = LabelOf(smooth.class_id);
        identity.score = smooth.score;
        identity.x0 = smooth.x0;
        identity.y0 = smooth.y0;
        identity.x1 = smooth.x1;
        identity.y1 = smooth.y1;
      }
      vision_msgs::msg::Detection2D detection;
      detection.header = message.header;
      FillDetection2D(identity, detection);
      if (i < valid.size() && valid[i] && i < grasps.size()) {
        const double rad = static_cast<double>(grasps[i].angle_deg) * kDegToRad;
        detection.bbox.center.theta = (sx == sy)
          ? rad
          : std::atan2(std::sin(rad) * sy, std::cos(rad) * sx);
        // Feed solid-material grasp centroid into /detections, clamped to +/-25% of bbox size
        // around the bbox center so single-frame contour glitches cannot jump the IBVS target.
        const float box_w = boxes[i].x1 - boxes[i].x0;
        const float box_h = boxes[i].y1 - boxes[i].y0;
        const float box_cx = 0.5F * (boxes[i].x0 + boxes[i].x1);
        const float box_cy = 0.5F * (boxes[i].y0 + boxes[i].y1);
        if (std::isfinite(grasps[i].center.x) && std::isfinite(grasps[i].center.y) &&
            box_w > 0.0F && box_h > 0.0F) {
          const float clamped_cx = std::clamp(
            grasps[i].center.x, box_cx - 0.25F * box_w, box_cx + 0.25F * box_w);
          const float clamped_cy = std::clamp(
            grasps[i].center.y, box_cy - 0.25F * box_h, box_cy + 0.25F * box_h);
          detection.bbox.center.position.x = static_cast<double>(clamped_cx) * sx;
          detection.bbox.center.position.y = static_cast<double>(clamped_cy) * sy;
        }
      }
      message.detections.push_back(std::move(detection));
    }
    if (want_det) {
      pub_detections_->publish(message);
    }
    if (want_target) {
      vision_msgs::msg::Detection2DArray target;
      target.header = message.header;
      if (!message.detections.empty()) {
        target.detections.push_back(message.detections.front());
      }
      pub_target_->publish(target);
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::string device_;
  std::atomic<float> conf_;
  std::atomic<float> iou_;
  std::atomic<float> roi_zoom_ratio_;
  std::atomic<bool> dual_scale_enabled_;
  std::atomic<float> dual_scale_zoom_;
  std::atomic<bool> auto_low_light_enhance_;
  V4l2CameraConfig camera_cfg_;
  std::mutex camera_cfg_mutex_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  bool topic_input_;
  std::string frame_id_;
  double display_period_;
  double output_period_;
  int annotated_width_;
  int capture_width_;
  int capture_height_;
  int coord_width_;
  int coord_height_;
  bool tracker_enabled_;
  bool class_agnostic_grasp_fallback_;
  bool compute_grasp_in_node_;
  RknnYoloPool detector_;
  std::vector<std::string> labels_;
  PublishRateGate publish_gate_;
  PublishRateGate display_gate_;
  std::mutex publish_mutex_;
  BoxCenterFilter center_filter_;
  std::mutex filter_mutex_;
  MultiObjectTracker tracker_;
  std::mutex tracker_mutex_;
  uint64_t last_tracked_seq_ = 0;
  std::unique_ptr<RknnFastSam> fastsam_;
  std::mutex fastsam_mutex_;
  bool fastsam_all_enabled_ = false;
  double fastsam_all_interval_s_ = 0.05;
  float fastsam_all_conf_ = 0.30F;
  float fastsam_min_area_ratio_ = 0.0015F;
  float fastsam_max_area_ratio_ = 0.35F;
  std::vector<FastSamBox> fastsam_boxes_;
  MultiObjectTracker fastsam_tracker_;
  std::chrono::steady_clock::time_point fastsam_boxes_at_{};
  std::mutex fastsam_boxes_mutex_;
  std::atomic<bool> fastsam_loop_started_{false};
  std::thread fastsam_thread_;
  bool fastsam_refine_target_ = false;
  double fastsam_refine_interval_s_ = 0.25;
  std::atomic<bool> fastsam_refine_started_{false};
  std::thread fastsam_refine_thread_;
  std::mutex refined_grasp_mutex_;
  GraspTarget refined_grasp_{};
  YoloBox refined_grasp_box_{};
  std::chrono::steady_clock::time_point refined_grasp_at_{};
  bool has_refined_grasp_ = false;
  MultiGraspPoseSmoother multi_grasp_smoother_{0.35F, 40.0F, 5};
  std::mutex grasp_smoother_mutex_;

  cv::VideoCapture capture_;
  std::mutex mutex_;
  std::condition_variable cond_;
  std::condition_variable stop_cv_;
  cv::Mat latest_;
  rclcpp::Time latest_stamp_{};
  uint64_t latest_seq_ = 0;
  std::atomic<uint64_t> last_committed_seq_{0};
  bool has_frame_ = false;
  uint64_t last_published_seq_ = 0;
  int topic_frames_ = 0;
  std::atomic<bool> stop_{false};
  int frames_ = 0;
  std::chrono::steady_clock::time_point last_publish_ {};
  std::chrono::steady_clock::time_point last_infer_dispatch_ {};
  std::atomic<size_t> last_det_count_{0};
  std::atomic<int64_t> last_nonzero_det_ns_{0};
  std::vector<YoloBox> boxes_;
  std::vector<GraspTarget> grasps_;
  std::vector<char> valid_;
  rclcpp::Time boxes_stamp_{};
  bool has_boxes_stamp_ = false;

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_detections_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_target_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_annotated_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_grasp_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_grasp_once_;

  std::atomic<bool> started_{false};
  std::atomic<bool> stopped_{false};
  std::vector<std::thread> infer_workers_;
  std::thread publish_thread_;
  std::thread capture_thread_;
};

std::shared_ptr<YoloGraspNode> CreateYoloGraspFromNode(
  rclcpp::Node::SharedPtr node, std::string * out_image = nullptr)
{
  const std::string model = DeclareOrGetParameter<std::string>(node, "model", "");
  const std::string labels = DeclareOrGetParameter<std::string>(node, "labels", "");
  const std::string device = DeclareOrGetParameter<std::string>(node, "device", "/dev/video0");
  const double raw_conf = DeclareOrGetParameter<double>(node, "conf", 0.35);
  const double conf = std::isfinite(raw_conf) ? std::clamp(raw_conf, 0.0, 1.0) : 0.35;
  const double raw_iou = DeclareOrGetParameter<double>(node, "iou", 0.45);
  const double iou = std::isfinite(raw_iou) ? std::clamp(raw_iou, 0.0, 1.0) : 0.45;
  const auto sanitize_fps = [](double v, double fallback) {
    if (!std::isfinite(v) || v < 0.0) {
      return fallback;
    }
    return v == 0.0 ? 0.0 : std::clamp(v, 0.1, 1000.0);
  };
  const double display_fps =
    sanitize_fps(DeclareOrGetParameter<double>(node, "display_fps", 15.0), 15.0);
  const double detection_fps =
    sanitize_fps(DeclareOrGetParameter<double>(node, "detection_fps", 25.0), 25.0);
  const std::string image = DeclareOrGetParameter<std::string>(node, "image", "");
  if (out_image != nullptr) {
    *out_image = image;
  }
  const std::string image_topic = DeclareOrGetParameter<std::string>(node, "image_topic", "");
  const bool topic_input = DeclareOrGetParameter<bool>(node, "use_topic_input", false);
  const std::string frame_id = DeclareOrGetParameter<std::string>(node, "frame_id", "camera_link");
  const double output_fps =
    sanitize_fps(DeclareOrGetParameter<double>(node, "output_fps", 25.0), 25.0);
  const int annotated_width = std::max(
    0, DeclareOrGetParameter<int>(node, "annotated_width", 320));
  const int npu_workers = std::clamp(
    DeclareOrGetParameter<int>(node, "npu_workers", 3), 1, 3);
  const int opencv_threads = DeclareOrGetParameter<int>(node, "opencv_threads", 2);
  const bool tracker_enabled = DeclareOrGetParameter<bool>(node, "tracker_enabled", true);
  const int tracker_min_hits = DeclareOrGetParameter<int>(node, "tracker_min_hits", 2);
  const int tracker_max_missed = DeclareOrGetParameter<int>(node, "tracker_max_missed", 4);
  const int tracker_max_emit_missed = DeclareOrGetParameter<int>(node, "tracker_max_emit_missed", -1);
  const bool auto_low_light_enhance = DeclareOrGetParameter<bool>(node, "auto_low_light_enhance", true);
  const bool class_agnostic_grasp_fallback =
    DeclareOrGetParameter<bool>(node, "class_agnostic_grasp_fallback", true);
  const std::string fastsam_model =
    DeclareOrGetParameter<std::string>(node, "fastsam_model", "");
  const bool compute_grasp_in_node =
    DeclareOrGetParameter<bool>(node, "compute_grasp_in_node", true);
  const int capture_width = DeclareOrGetParameter<int>(node, "capture_width", kCaptureWidth);
  const int capture_height = DeclareOrGetParameter<int>(node, "capture_height", kCaptureHeight);
  const int coord_width = DeclareOrGetParameter<int>(node, "coord_width", 0);
  const int coord_height = DeclareOrGetParameter<int>(node, "coord_height", 0);
  const double raw_roi_zoom = DeclareOrGetParameter<double>(node, "roi_zoom_ratio", 1.0);
  const float roi_zoom_ratio = std::isfinite(raw_roi_zoom)
    ? static_cast<float>(std::clamp(raw_roi_zoom, 0.35, 1.0))
    : 1.0F;
  const bool dual_scale_enabled = DeclareOrGetParameter<bool>(node, "dual_scale_enabled", true);
  const double raw_dual_zoom = DeclareOrGetParameter<double>(node, "dual_scale_zoom", 0.55);
  const float dual_scale_zoom = std::isfinite(raw_dual_zoom)
    ? static_cast<float>(std::clamp(raw_dual_zoom, 0.35, 0.90))
    : 0.55F;
  V4l2CameraConfig camera_cfg;
  camera_cfg.dynamic_fps = DeclareOrGetParameter<bool>(node, "camera_dynamic_fps", false);
  const auto read_camera_int =
    [&node](const char * name, int fallback, bool (*valid)(int64_t)) {
      const int64_t v = DeclareOrGetParameter<int64_t>(node, name, fallback);
      return valid(v) ? static_cast<int>(v) : fallback;
    };
  camera_cfg.power_line_hz =
    read_camera_int("camera_power_line_hz", 50, ValidPowerLineHz);
  camera_cfg.exposure = read_camera_int("camera_exposure", -1, ValidExposure);
  camera_cfg.wb_temp = read_camera_int("camera_wb_temp", -1, ValidWbTemp);
  camera_cfg.backlight_comp =
    read_camera_int("camera_backlight_comp", -1, ValidBacklightComp);
  camera_cfg.sharpness =
    read_camera_int("camera_sharpness", -1, ValidSharpness);
  camera_cfg.contrast =
    read_camera_int("camera_contrast", -1, ValidContrast);

  // Cap OpenCV thread pool so it does not starve Nav2/SLAM on RK3588.
  if (opencv_threads > 0) {
    cv::setNumThreads(opencv_threads);
  }

  return std::make_shared<YoloGraspNode>(
    node, model, device, static_cast<float>(conf), static_cast<float>(iou), labels, display_fps,
    image_topic, topic_input, detection_fps, frame_id, output_fps, annotated_width,
    npu_workers, tracker_enabled, tracker_min_hits, tracker_max_missed,
    class_agnostic_grasp_fallback, fastsam_model, compute_grasp_in_node,
    capture_width, capture_height, roi_zoom_ratio, camera_cfg,
    dual_scale_enabled, dual_scale_zoom, coord_width, coord_height,
    tracker_max_emit_missed, auto_low_light_enhance);
}

#ifdef UMEONIGIRI_COMPONENT_ONLY
class YoloGraspComponent : public rclcpp::Node
{
public:
  explicit YoloGraspComponent(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("yolo_grasp", options)
  {
    // Defer RKNN model init to a one-shot timer so shared_from_this() is valid
    // and container parallel node instantiation is not blocked by NPU loading.
    init_timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {
      init_timer_->cancel();
      Initialize();
    });
  }

  ~YoloGraspComponent() override
  {
    Shutdown();
  }

  void Shutdown()
  {
    if (shutdown_done_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    stopping_->store(true, std::memory_order_release);
    if (init_timer_) {
      init_timer_->cancel();
    }
    std::shared_ptr<YoloGraspNode> local_grasp;
    {
      std::lock_guard<std::mutex> lock(grasp_mtx_);
      local_grasp = std::move(grasp_);
    }
    if (local_grasp) {
      local_grasp->Stop();
    }
  }

private:
  void Initialize()
  {
    if (stopping_->load(std::memory_order_acquire) || !rclcpp::ok()) {
      return;
    }
    try {
      auto self = shared_from_this();
      auto created = CreateYoloGraspFromNode(self);
      {
        std::lock_guard<std::mutex> lock(grasp_mtx_);
        if (stopping_->load(std::memory_order_acquire)) {
          return;
        }
        grasp_ = created;
      }
      // Run full Shutdown() on rclcpp shutdown to break the YoloGraspComponent <-> grasp_::node_
      // shared_ptr cycle and join all NPU/capture/publish worker threads cleanly.
      auto weak_self = std::weak_ptr<YoloGraspComponent>(
          std::static_pointer_cast<YoloGraspComponent>(self));
      auto stopping = stopping_;
      rclcpp::on_shutdown([stopping, weak_self] {
        stopping->store(true, std::memory_order_release);
        if (auto comp = weak_self.lock()) {
          comp->Shutdown();
        }
      });
      created->StartBackground();
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "yolo_grasp_node 起動に失敗 (2秒後に再接続): %s", e.what());
      if (stopping_->load(std::memory_order_acquire) || !rclcpp::ok()) {
        return;
      }
      // Delegate constructor failures (missing model/camera/NPU) to a reconnect timer.
      init_timer_ = create_wall_timer(std::chrono::seconds(2), [this] {
        init_timer_->cancel();
        Initialize();
      });
    }
  }

  rclcpp::TimerBase::SharedPtr init_timer_;
  std::shared_ptr<std::atomic<bool>> stopping_{std::make_shared<std::atomic<bool>>(false)};
  std::atomic<bool> shutdown_done_{false};
  std::mutex grasp_mtx_;
  std::shared_ptr<YoloGraspNode> grasp_;
};
#endif

}  // namespace umeonigiri_vision

#ifdef UMEONIGIRI_COMPONENT_ONLY
RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_vision::YoloGraspComponent)
#else
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("yolo_grasp");
  std::string image;
  try {
    auto grasp = umeonigiri_vision::CreateYoloGraspFromNode(node, &image);
    if (image.empty()) {
      grasp->Run();
    } else {
      grasp->RunOnce(image);
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "起動に失敗: %s\n", e.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
#endif
