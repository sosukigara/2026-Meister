// SPDX-License-Identifier: MIT
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <httplib.h>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

#include "umeonigiri_vision/image_util.hpp"
#include "umeonigiri_vision/vision_web_page.hpp"

namespace umeonigiri_vision {
namespace {

using json = nlohmann::json;
using SteadyClock = std::chrono::steady_clock;

// Short window so the page reacts visibly when inference stalls.
constexpr double kRateWindowS = 2.0;
constexpr std::size_t kMaxSamples = 60;

std::vector<std::string> LoadLabels(const std::string& path) {
  std::vector<std::string> labels;
  if (path.empty()) {
    return labels;
  }
  FILE* file = std::fopen(path.c_str(), "r");
  if (file == nullptr) {
    return labels;
  }
  char line[512];
  while (std::fgets(line, sizeof(line), file) != nullptr) {
    std::string label(line);
    while (!label.empty() &&
           (label.back() == '\n' || label.back() == '\r')) {
      label.pop_back();
    }
    labels.push_back(label);
  }
  std::fclose(file);
  return labels;
}

}  // namespace

class VisionWebNode final : public rclcpp::Node {
 public:
  VisionWebNode() : rclcpp::Node("vision_web") {
    host_ = declare_parameter<std::string>("host", "0.0.0.0");
    const int raw_port = static_cast<int>(declare_parameter<int>("port", 8099));
    port_ = (raw_port > 0 && raw_port <= 65535) ? raw_port : 8099;
    if (port_ != raw_port) {
      RCLCPP_WARN(get_logger(), "port=%d は範囲外のため 8099 を使用します", raw_port);
    }
    const int raw_quality = static_cast<int>(declare_parameter<int>("jpeg_quality", 80));
    jpeg_quality_ = std::clamp(raw_quality, 1, 100);
    const std::string image_topic =
        declare_parameter<std::string>("image_topic", "/detection_image");
    const std::string detections_topic =
        declare_parameter<std::string>("detections_topic", "/detections");
    std::string labels_path = declare_parameter<std::string>("labels", "");
    if (labels_path.empty()) {
      labels_path = ament_index_cpp::get_package_share_directory(
                        "umeonigiri_vision") +
                    "/config/coco_labels.txt";
    }
    labels_ = LoadLabels(labels_path);
    if (labels_.empty()) {
      RCLCPP_WARN(get_logger(), "ラベルを読めません: %s", labels_path.c_str());
    }

    // SensorDataQoS (BEST_EFFORT) connects to both yolo_grasp_node (BEST_EFFORT) and
    // detection_node (RELIABLE), preventing silent zero-frame drops on NPU.
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { OnImage(*msg); });
    sub_detections_ = create_subscription<vision_msgs::msg::Detection2DArray>(
        detections_topic, rclcpp::QoS(10),
        [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
          OnDetections(*msg);
        });

    RCLCPP_INFO(get_logger(), "web view: http://%s:%d (%s, %s)",
                host_.c_str(), port_, image_topic.c_str(),
                detections_topic.c_str());
    server_thread_ = std::thread([this]() { Serve(); });
  }

  ~VisionWebNode() override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    frame_cv_.notify_all();
    server_.stop();
    if (server_thread_.joinable()) {
      server_thread_.join();
    }
  }

  // False only when the port could not be bound (the page can never be served).
  bool listening() const { return listened_; }

 private:
  struct Detection {
    std::string label;
    double score;
    double cx, cy, w, h;
  };

  void OnImage(const sensor_msgs::msg::Image& msg) {
    try {
      const cv::Mat bgr = BgrViewOrConvertFromImageMsg(msg);
      std::vector<unsigned char> jpeg;
      if (!cv::imencode(".jpg", bgr, jpeg,
                        {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_})) {
        return;
      }
      const int64_t received_ns = now().nanoseconds();
      const int64_t stamp_ns =
          static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL +
          static_cast<int64_t>(msg.header.stamp.nanosec);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        jpeg_ = std::move(jpeg);
        ++seq_;
        width_ = static_cast<int>(msg.width);
        height_ = static_cast<int>(msg.height);
        frame_times_.push_back(SteadyClock::now());
        if (frame_times_.size() > kMaxSamples) {
          frame_times_.pop_front();
        }
        if (stamp_ns > 0 && received_ns >= stamp_ns && (received_ns - stamp_ns) < 10000000000LL) {
          latencies_ms_.push_back(
              static_cast<double>(received_ns - stamp_ns) / 1e6);
          if (latencies_ms_.size() > kMaxSamples) {
            latencies_ms_.pop_front();
          }
        }
      }
      frame_cv_.notify_all();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "画像変換に失敗: %s", e.what());
    }
  }

  void OnDetections(const vision_msgs::msg::Detection2DArray& msg) {
    std::vector<Detection> out;
    out.reserve(msg.detections.size());
    for (const auto& det : msg.detections) {
      if (det.results.empty()) {
        continue;
      }
      const auto& hyp = det.results.front().hypothesis;
      int class_id = -1;
      if (!hyp.class_id.empty()) {
        char* end = nullptr;
        errno = 0;
        const long parsed = std::strtol(hyp.class_id.c_str(), &end, 10);
        if (errno == 0 && end == hyp.class_id.c_str() + hyp.class_id.size() &&
            parsed >= -2147483648L && parsed <= 2147483647L) {
          class_id = static_cast<int>(parsed);
        }
      }
      const std::string label =
          (class_id >= 0 && class_id < static_cast<int>(labels_.size()))
              ? labels_[static_cast<std::size_t>(class_id)]
              : "class " + hyp.class_id;
      if (!std::isfinite(hyp.score) ||
          !std::isfinite(det.bbox.center.position.x) ||
          !std::isfinite(det.bbox.center.position.y) ||
          !std::isfinite(det.bbox.size_x) ||
          !std::isfinite(det.bbox.size_y)) {
        continue;
      }
      out.push_back({label, hyp.score, det.bbox.center.position.x,
                     det.bbox.center.position.y, det.bbox.size_x,
                     det.bbox.size_y});
    }
    std::sort(out.begin(), out.end(),
              [](const Detection& a, const Detection& b) {
                return a.score > b.score;
              });
    std::lock_guard<std::mutex> lock(mutex_);
    detections_ = std::move(out);
  }

  json Snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now_tp = SteadyClock::now();
    int recent = 0;
    // Span runs from the newest frame back to the oldest one inside the window.
    double span_s = 0.0;
    for (auto it = frame_times_.rbegin(); it != frame_times_.rend(); ++it) {
      const double age = std::chrono::duration<double>(now_tp - *it).count();
      if (age > kRateWindowS) {
        break;
      }
      ++recent;
      span_s = age;
    }
    const double rate = (recent > 1 && span_s > 0.0)
                            ? (recent - 1) / span_s
                            : 0.0;
    double latency = 0.0;
    for (double v : latencies_ms_) {
      latency += v;
    }
    if (!latencies_ms_.empty()) {
      latency /= static_cast<double>(latencies_ms_.size());
    }

    json out;
    out["rate"] = std::round(rate * 10.0) / 10.0;
    out["latency_ms"] = std::round(latency * 10.0) / 10.0;
    out["has_frame"] = !jpeg_.empty();
    out["size"] = json::array({width_, height_});
    out["detections"] = json::array();
    for (const auto& d : detections_) {
      out["detections"].push_back(
          {{"label", d.label},
           {"score", std::round(d.score * 1000.0) / 1000.0},
           {"cx", d.cx},
           {"cy", d.cy},
           {"w", d.w},
           {"h", d.h}});
    }
    return out;
  }

  void Serve() {
    server_.Get("/", [](const httplib::Request&, httplib::Response& res) {
      res.set_content(kVisionWebPage, "text/html; charset=utf-8");
    });
    server_.Get("/favicon.ico", [](const httplib::Request&,
                                   httplib::Response& res) {
      res.status = 204;
    });
    server_.Get("/stats",
                [this](const httplib::Request&, httplib::Response& res) {
                  res.set_header("Cache-Control", "no-store");
                  res.set_content(Snapshot().dump(-1, ' ', false,
                                                  json::error_handler_t::replace),
                                  "application/json");
                });
    server_.Get("/mjpeg", [this, clients = mjpeg_clients_](
                              const httplib::Request&, httplib::Response& res) {
      res.set_header("Cache-Control", "no-store");
      constexpr int kMaxMjpegClients = 4;
      if (clients->fetch_add(1) >= kMaxMjpegClients) {
        clients->fetch_sub(1);
        res.status = 503;
        res.set_header("Retry-After", "1");
        return;
      }
      auto client_guard = std::shared_ptr<void>(
          nullptr, [clients](void*) { clients->fetch_sub(1); });
      auto last_seq = std::make_shared<int64_t>(0);
      res.set_chunked_content_provider(
          "multipart/x-mixed-replace; boundary=frame",
          [this, last_seq, client_guard](std::size_t, httplib::DataSink& sink) {
            (void)client_guard;
            std::vector<unsigned char> frame;
            {
              std::unique_lock<std::mutex> lock(mutex_);
              // Wait for a non-empty fresh frame so early clients never receive a 0-byte JPEG chunk.
              frame_cv_.wait_for(lock, std::chrono::milliseconds(200), [&]() {
                return stopping_ || (seq_ != *last_seq && !jpeg_.empty());
              });
              if (stopping_ || seq_ == *last_seq || jpeg_.empty()) {
                return !stopping_;
              }
              *last_seq = seq_;
              frame = jpeg_;
            }
            const std::string head =
                "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                std::to_string(frame.size()) + "\r\n\r\n";
            if (!sink.write(head.data(), head.size()) ||
                !sink.write(reinterpret_cast<const char*>(frame.data()),
                            frame.size())) {
              return false;
            }
            return sink.write("\r\n", 2);
          });
    });

    listened_ = server_.bind_to_port(host_, port_);
    if (!listened_) {
      RCLCPP_ERROR(get_logger(), "web view を %s:%d で待ち受けできません",
                   host_.c_str(), port_);
      rclcpp::shutdown();
      return;
    }
    server_.listen_after_bind();
  }

  std::string host_;
  int port_;
  int jpeg_quality_;
  std::vector<std::string> labels_;

  mutable std::mutex mutex_;
  std::condition_variable frame_cv_;
  std::vector<unsigned char> jpeg_;
  int64_t seq_ = 0;
  int width_ = 0;
  int height_ = 0;
  bool stopping_ = false;
  std::deque<SteadyClock::time_point> frame_times_;
  std::deque<double> latencies_ms_;
  std::vector<Detection> detections_;

  httplib::Server server_;
  std::thread server_thread_;
  std::atomic<bool> listened_{false};
  std::shared_ptr<std::atomic<int>> mjpeg_clients_{
      std::make_shared<std::atomic<int>>(0)};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr
      sub_detections_;
};

}  // namespace umeonigiri_vision

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<umeonigiri_vision::VisionWebNode>();
  rclcpp::spin(node);
  // A failed bind shuts the node down immediately; report it as a failure.
  const bool ok = node->listening();
  node.reset();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
