// Minimal ROS 2 node running FastSAM-x on RK3588 NPU (based on cqu20160901/FastSAM_rknn_Cplusplus).
// Usage: fastsam_stream <model.rknn> [/dev/video0] [topic]
#include <sys/time.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "postprocess.h"
#include "rknn_api.h"

namespace {

struct Rect {
  int xmin = 0;
  int ymin = 0;
  int xmax = 0;
  int ymax = 0;
  float conf = 0.0f;
};

constexpr int kCaptureWidth = 640;
constexpr int kCaptureHeight = 480;

double NowMs() {
  struct timeval tv {};
  gettimeofday(&tv, nullptr);
  return tv.tv_sec * 1000.0 + tv.tv_usec / 1000.0;
}

}  // namespace

class FastSamNode : public rclcpp::Node {
 public:
  FastSamNode(const std::string& model_path, const std::string& device,
              const std::string& topic)
      : rclcpp::Node("fastsam_x"), device_(device) {
    // QoS depth 1: display only needs the latest frame.
    pub_ = create_publisher<sensor_msgs::msg::Image>(topic, 1);
    if (!LoadModel(model_path)) {
      throw std::runtime_error("RKNN モデルを読めません: " + model_path);
    }
    cap_.open(device_, cv::CAP_V4L2);
    if (!cap_.isOpened()) {
      if (ctx_ != 0) {
        rknn_destroy(ctx_);
        ctx_ = 0;
      }
      throw std::runtime_error("カメラを開けません: " + device_);
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, kCaptureWidth);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, kCaptureHeight);
    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    input_.index = 0;
    input_.type = RKNN_TENSOR_UINT8;
    input_.size = input_w_ * input_h_ * 3;
    input_.fmt = RKNN_TENSOR_NHWC;
    input_.pass_through = 0;
    outputs_ = std::vector<rknn_output>(n_output_);
    RCLCPP_INFO(get_logger(), "モデル入力 %dx%d, 出力 %d 本, カメラ %s",
                input_w_, input_h_, n_output_, device_.c_str());
  }

  ~FastSamNode() override {
    // Output buffers are released per frame; do not double-free here.
    if (ctx_ != 0) {
      rknn_destroy(ctx_);
      ctx_ = 0;
    }
    cap_.release();
  }

  void Spin() {
    // Decouple capture/publish (25 fps) from inference (~180 ms / 5.5 fps) so display stays live.
    std::thread infer([this] { InferLoop(); });
    auto stop_infer = [&]() {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_.store(true);
      }
      cond_.notify_all();
      if (infer.joinable()) infer.join();
    };
    try {
      CaptureAndPublish();
    } catch (...) {
      stop_infer();
      throw;
    }
    stop_infer();
  }

  void CaptureAndPublish() {
    while (rclcpp::ok() && !stop_.load()) {
      cv::Mat frame;
      if (!cap_.read(frame) || frame.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "フレーム取得に失敗");
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (has_frame_) {
          ++dropped_;
        }
        latest_ = frame;
        latest_at_ms_ = NowMs();
        has_frame_ = true;
      }
      cond_.notify_one();
      Publish(Compose(frame));
      ++frame_;
      if (frame_ % 50 == 0) {
        int infer_count = 0;
        long dropped = 0;
        double mask_at_ms = 0.0;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          infer_count = infer_count_;
          dropped = dropped_;
          mask_at_ms = mask_at_ms_;
        }
        const double mask_delay_ms = (infer_count > 0 && mask_at_ms > 0.0)
                                         ? (NowMs() - mask_at_ms)
                                         : -1.0;
        RCLCPP_INFO(get_logger(),
                    "配信 %d フレーム  推論 %d 回  捨てた %ld  マスク遅延 %.0f ms",
                    frame_, infer_count, dropped, mask_delay_ms);
      }
    }
  }

  void InferLoop() {
    while (!stop_.load()) {
      cv::Mat frame;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cond_.wait(lock, [this] { return has_frame_ || stop_.load(); });
        if (stop_.load()) break;
        frame = latest_.clone();
        has_frame_ = false;
      }
      const double t0 = NowMs();
      cv::Mat mask;
      std::vector<Rect> rects;
      try {
        if (frame.empty() || frame.type() != CV_8UC3) {
          continue;
        }
        if (!RunInference(frame, mask, rects)) {
          continue;
        }
      } catch (const std::exception& ex) {
        RCLCPP_ERROR(get_logger(), "FastSAM inference exception: %s", ex.what());
        continue;
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "FastSAM inference unknown exception");
        continue;
      }
      const double t1 = NowMs();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        mask_overlay_ = mask;
        rects_ = rects;
        mask_at_ms_ = NowMs();
        last_infer_ms_ = t1 - t0;
        ++infer_count_;
      }
    }
  }

  cv::Mat Compose(const cv::Mat& bgr) {
    cv::Mat mask;
    std::vector<Rect> rects;
    double last_infer_ms = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      mask = mask_overlay_;
      rects = rects_;
      last_infer_ms = last_infer_ms_;
    }
    cv::Mat canvas = bgr.clone();
    if (!mask.empty() && mask.size() == bgr.size()) {
      cv::addWeighted(canvas, 0.45, mask, 0.55, 0, canvas);
    }
    for (const Rect& r : rects) {
      const cv::Point center((r.xmin + r.xmax) / 2, (r.ymin + r.ymax) / 2);
      cv::putText(canvas, cv::format("%.2f", r.conf),
                  cv::Point(r.xmin, std::max(12, r.ymin - 4)),
                  cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
      cv::circle(canvas, center, 4, cv::Scalar(0, 255, 255), -1);
    }
    cv::putText(canvas,
                cv::format("mask %.0fms (%d obj)  display %d", last_infer_ms,
                           static_cast<int>(rects.size()), frame_),
                cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(255, 255, 255), 2);
    return canvas;
  }


 private:

  bool LoadModel(const std::string& path) {
    FILE* fp = fopen(path.c_str(), "rb");
    if (fp == nullptr) {
      RCLCPP_ERROR(get_logger(), "open failed: %s", path.c_str());
      return false;
    }
    if (fseek(fp, 0, SEEK_END) != 0) {
      fclose(fp);
      return false;
    }
    const long size = ftell(fp);
    if (size <= 0 || fseek(fp, 0, SEEK_SET) != 0) {
      fclose(fp);
      return false;
    }
    std::vector<char> data(static_cast<size_t>(size));
    if (fread(data.data(), 1, data.size(), fp) != data.size()) {
      fclose(fp);
      return false;
    }
    fclose(fp);

    if (rknn_init(&ctx_, data.data(), data.size(), 0, nullptr) != 0) {
      ctx_ = 0;
      return false;
    }
    auto fail_model = [&]() {
      if (ctx_ != 0) {
        rknn_destroy(ctx_);
        ctx_ = 0;
      }
      return false;
    };
    rknn_input_output_num io_num {};
    if (rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num)) != 0) {
      return fail_model();
    }
    n_input_ = static_cast<int>(io_num.n_input);
    n_output_ = static_cast<int>(io_num.n_output);
    if (n_input_ != 1 || n_output_ <= 0) {
      return fail_model();
    }

    rknn_tensor_attr in_attr {};
    in_attr.index = 0;
    if (rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &in_attr, sizeof(in_attr)) != 0 ||
        in_attr.n_dims < 4) {
      return fail_model();
    }
    if (in_attr.fmt == RKNN_TENSOR_NCHW) {
      input_h_ = static_cast<int>(in_attr.dims[2]);
      input_w_ = static_cast<int>(in_attr.dims[3]);
    } else {
      input_h_ = static_cast<int>(in_attr.dims[1]);
      input_w_ = static_cast<int>(in_attr.dims[2]);
    }
    if (input_w_ <= 0 || input_h_ <= 0) {
      return fail_model();
    }

    out_scales_.assign(static_cast<size_t>(n_output_), 0.0f);
    out_zps_.assign(static_cast<size_t>(n_output_), 0);
    proto_idx_ = -1;
    proto_h_ = 0;
    proto_w_ = 0;
    for (int i = 0; i < n_output_; ++i) {
      rknn_tensor_attr attr {};
      attr.index = i;
      if (rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr)) != 0) {
        return fail_model();
      }
      out_scales_[i] = attr.scale;
      out_zps_[i] = attr.zp;
      if (attr.n_dims == 4) {
        int c = 0;
        int h = 0;
        int w = 0;
        if (attr.fmt == RKNN_TENSOR_NCHW) {
          c = static_cast<int>(attr.dims[1]);
          h = static_cast<int>(attr.dims[2]);
          w = static_cast<int>(attr.dims[3]);
        } else if (attr.fmt == RKNN_TENSOR_NHWC) {
          h = static_cast<int>(attr.dims[1]);
          w = static_cast<int>(attr.dims[2]);
          c = static_cast<int>(attr.dims[3]);
        }
        if (c == 32 && h > 0 && w > 0) {
          proto_idx_ = i;
          proto_h_ = h;
          proto_w_ = w;
        }
      }
    }
    if (proto_idx_ < 0) {
      RCLCPP_ERROR(get_logger(), "プロトタイプマスク出力 (32ch) が見つかりません");
      return fail_model();
    }
    return true;
  }

  bool RunInference(const cv::Mat& bgr, cv::Mat& mask_out, std::vector<Rect>& rects_out) {
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    cv::Mat resized;
    if (rgb.cols != input_w_ || rgb.rows != input_h_) {
      cv::resize(rgb, resized, cv::Size(input_w_, input_h_));
    } else {
      resized = rgb;
    }
    if (!resized.isContinuous()) {
      resized = resized.clone();
    }
    input_.buf = resized.data;

    int ret = rknn_inputs_set(ctx_, n_input_, &input_);
    if (ret < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "rknn_inputs_set failed: %d", ret);
      return false;
    }
    ret = rknn_run(ctx_, nullptr);
    if (ret < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "rknn_run failed: %d", ret);
      return false;
    }
    for (int i = 0; i < n_output_; ++i) {
      outputs_[i] = rknn_output{};
      outputs_[i].index = static_cast<uint32_t>(i);
      outputs_[i].want_float = 0;
      outputs_[i].is_prealloc = 0;
    }
    ret = rknn_outputs_get(ctx_, n_output_, outputs_.data(), nullptr);
    if (ret < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "rknn_outputs_get failed: %d", ret);
      return false;
    }

    // postprocess.cc expects raw int8_t* pointers.
    std::vector<int8_t*> blobs(static_cast<size_t>(n_output_));
    bool valid_outputs = true;
    for (int i = 0; i < n_output_; ++i) {
      blobs[i] = static_cast<int8_t*>(outputs_[i].buf);
      if (blobs[i] == nullptr) valid_outputs = false;
    }

    std::vector<float> flat;
    cv::Mat seg_mask = cv::Mat::zeros(proto_h_, proto_w_, CV_8UC3);
    if (valid_outputs) {
      GetResultRectFastSAM post;
      post.GetConvDetectionResult(blobs.data(), out_zps_, out_scales_, flat, seg_mask);
    }
    rknn_outputs_release(ctx_, n_output_, outputs_.data());
    if (!valid_outputs) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "rknn output buffer is null");
      return false;
    }

    cv::resize(seg_mask, mask_out, cv::Size(bgr.cols, bgr.rows), 0, 0, cv::INTER_LINEAR);
    rects_out.clear();
    for (int i = 0; i + 5 < static_cast<int>(flat.size()); i += 6) {
      Rect r;
      r.conf = flat[i + 1];
      r.xmin = static_cast<int>(flat[i + 2] * bgr.cols + 0.5f);
      r.ymin = static_cast<int>(flat[i + 3] * bgr.rows + 0.5f);
      r.xmax = static_cast<int>(flat[i + 4] * bgr.cols + 0.5f);
      r.ymax = static_cast<int>(flat[i + 5] * bgr.rows + 0.5f);
      rects_out.push_back(r);
    }
    return true;
  }

  void Publish(const cv::Mat& bgr) {
    sensor_msgs::msg::Image msg;
    msg.header.stamp = now();
    msg.header.frame_id = "camera_link";
    msg.height = static_cast<uint32_t>(bgr.rows);
    msg.width = static_cast<uint32_t>(bgr.cols);
    msg.encoding = "bgr8";
    msg.is_bigendian = 0;
    msg.step = static_cast<uint32_t>(bgr.cols * bgr.channels());
    const size_t bytes = static_cast<size_t>(msg.step) * msg.height;
    msg.data.resize(bytes);
    if (bgr.isContinuous()) {
      memcpy(msg.data.data(), bgr.data, bytes);
    } else {
      for (int y = 0; y < bgr.rows; ++y) {
        memcpy(msg.data.data() + static_cast<size_t>(y) * msg.step,
               bgr.ptr(y), msg.step);
      }
    }
    pub_->publish(msg);
  }

  rknn_context ctx_ {};
  int n_input_ = 0;
  int n_output_ = 0;
  int input_w_ = 0;
  int input_h_ = 0;
  int proto_idx_ = -1;
  int proto_h_ = 0;
  int proto_w_ = 0;
  rknn_input input_ {};
  std::vector<rknn_output> outputs_;
  std::vector<float> out_scales_;
  std::vector<int32_t> out_zps_;
  std::string device_;
  cv::VideoCapture cap_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  int frame_ = 0;
  cv::Mat latest_;
  double latest_at_ms_ = 0.0;
  cv::Mat mask_overlay_;
  std::vector<Rect> rects_;
  double mask_at_ms_ = 0.0;
  double last_infer_ms_ = 0.0;
  int infer_count_ = 0;
  std::mutex mutex_;
  std::condition_variable cond_;
  bool has_frame_ = false;
  std::atomic<bool> stop_{false};
  long dropped_ = 0;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const std::string model = (argc > 1) ? argv[1] : "model/RK3588/FastSAM-x_640x352.rknn";
  const std::string device = (argc > 2) ? argv[2] : "/dev/video0";
  const std::string topic = (argc > 3) ? argv[3] : "/fastsam_image";
  try {
    auto node = std::make_shared<FastSamNode>(model, device, topic);
    node->Spin();
  } catch (const std::exception& e) {
    fprintf(stderr, "%s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
