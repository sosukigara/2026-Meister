// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/vision_routes.hpp"

#include <atomic>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

constexpr char kBoundary[] = "meisterframe";
constexpr int kMaxMjpegStreams = 4;

// Bounds wait in Latest() so chunked provider can detect client disconnects.
constexpr double kFrameWaitSeconds = 1.0;

// Write header and JPEG separately to avoid copying multi-KB frames.
std::string MjpegHeader(const VisionFrame& frame) {
  std::string header = "--";
  header += kBoundary;
  header += "\r\nContent-Type: image/jpeg\r\nContent-Length: ";
  header += std::to_string(frame.jpeg.size());
  header += "\r\nX-Seq: ";
  header += std::to_string(frame.seq);
  header += "\r\n\r\n";
  return header;
}

bool ParseEnabled(const std::string& body, bool& enabled, std::string& error) {
  if (body.empty()) {
    error = "invalid content length";
    return false;
  }
  try {
    const json parsed = json::parse(body);
    const json& value = parsed.at("enabled");
    if (!value.is_boolean()) {
      error = "enabled must be a boolean";
      return false;
    }
    enabled = value.get<bool>();
  } catch (const std::exception& exc) {
    error = exc.what();
    return false;
  }
  return true;
}

}  // namespace

void RegisterVisionRoutes(httplib::Server& server, VisionSource& vision_source) {
  auto active_streams = std::make_shared<std::atomic<int>>(0);

  server.Get("/api/vision", [&vision_source](const httplib::Request&,
                                             httplib::Response& res) {
    json payload = vision_source.Status();
    payload["image_url"] = "/api/vision.jpg";
    payload["stream_url"] = "/api/vision.mjpg";
    // Polled status must never be served from a browser/proxy cache.
    res.set_header("Cache-Control", "no-store");
    SendJson(res, payload);
  });

  server.Get("/api/vision.jpg", [&vision_source](const httplib::Request&,
                                                 httplib::Response& res) {
    const std::optional<VisionFrame> frame = vision_source.Latest(-1, 0.0);
    if (!frame) {
      res.status = 404;
      return;
    }
    // no-store prevents caching stale frames.
    res.set_header("Cache-Control", "no-store");
    res.set_header("X-Seq", std::to_string(frame->seq));
    res.set_content(frame->jpeg, "image/jpeg");
  });

  server.Get("/api/vision.mjpg", [&vision_source, active_streams](
                                      const httplib::Request&,
                                      httplib::Response& res) {
    const json status = vision_source.Status();
    if (!status.value("monitor", false)) {
      // 204 when monitor is off.
      res.status = 204;
      return;
    }
    int cur = active_streams->load(std::memory_order_relaxed);
    while (cur < kMaxMjpegStreams &&
           !active_streams->compare_exchange_weak(cur, cur + 1, std::memory_order_relaxed)) {
    }
    if (cur >= kMaxMjpegStreams) {
      SendJson(res, json{{"error", "too many mjpeg streams"}}, 503);
      return;
    }
    struct StreamGuard {
      explicit StreamGuard(std::shared_ptr<std::atomic<int>> c) : counter(std::move(c)) {}
      StreamGuard(const StreamGuard&) = delete;
      StreamGuard& operator=(const StreamGuard&) = delete;
      std::shared_ptr<std::atomic<int>> counter;
      ~StreamGuard() {
        if (counter) counter->fetch_sub(1, std::memory_order_relaxed);
      }
    };
    auto guard = std::make_shared<StreamGuard>(active_streams);
    res.set_header("Cache-Control", "no-store");
    auto last_seq = std::make_shared<long>(-1);
    auto frame_buf = std::make_shared<std::string>();
    res.set_chunked_content_provider(
        "multipart/x-mixed-replace; boundary=" + std::string(kBoundary),
        [&vision_source, last_seq, frame_buf, guard](std::size_t, httplib::DataSink& sink) {
          if (!sink.is_writable() || !vision_source.IsEnabled() ||
              vision_source.IsShuttingDown()) {
            return false;
          }
          const std::optional<VisionFrame> frame =
              vision_source.Latest(*last_seq, kFrameWaitSeconds);
          if (!frame) {
            return sink.is_writable() && vision_source.IsEnabled() &&
                   !vision_source.IsShuttingDown();
          }
          *last_seq = frame->seq;
          const std::string header = MjpegHeader(*frame);
          frame_buf->clear();
          frame_buf->reserve(header.size() + frame->jpeg.size() + 2);
          frame_buf->append(header);
          frame_buf->append(frame->jpeg);
          frame_buf->append("\r\n", 2);
          return sink.write(frame_buf->data(), frame_buf->size());
        });
  });

  server.Post("/api/vision", [&vision_source](const httplib::Request& req,
                                              httplib::Response& res) {
    bool enabled = false;
    std::string error;
    if (!ParseEnabled(req.body, enabled, error)) {
      SendJson(res, json{{"error", error}}, 400);
      return;
    }
    vision_source.SetEnabled(enabled);
    SendJson(res, json{{"monitor", enabled}});
  });
}

}  // namespace umeonigiri_webnav
