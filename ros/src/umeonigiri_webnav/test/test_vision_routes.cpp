// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "stub_param_source.hpp"
#include "umeonigiri_webnav/http_app.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {
namespace {

using json = nlohmann::json;

class StubVisionSource : public VisionSource {
 public:
  json Status() override {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
  }
  std::optional<VisionFrame> Latest(long after_seq, double) override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_frame_ && after_seq < seq_) {
        return VisionFrame{seq_, jpeg_};
      }
    }
    // Brief sleep avoids spinning httplib's chunked loop.
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    return std::nullopt;
  }
  void SetEnabled(bool enabled) override {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
    status_["monitor"] = enabled;
  }
  bool IsEnabled() const override {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
  }

  bool enabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
  }
  void SetFrame(std::string jpeg) {
    std::lock_guard<std::mutex> lock(mutex_);
    jpeg_ = std::move(jpeg);
    has_frame_ = true;
    ++seq_;
    status_["has_frame"] = true;
  }

 private:
  mutable std::mutex mutex_;
  json status_ = json{{"monitor", true}, {"has_frame", false}};
  std::string jpeg_;
  long seq_ = 0;
  bool has_frame_ = false;
  bool enabled_ = true;
};

class StubMapSource : public MapSource {
 public:
  std::optional<json> Metadata() override { return std::nullopt; }
  std::optional<MapImage> RenderPng() override { return std::nullopt; }
  std::optional<json> RobotPose() override { return std::nullopt; }
};

class StubNavSink : public NavSink {
 public:
  json Status() const override { return json{{"state", "idle"}}; }
  void Submit(const std::vector<Waypoint>&) override {}
  void Cancel() override {}
};

struct Reply {
  int status = 0;
  std::string body;
  httplib::Headers headers;

  std::string Header(const std::string& key) const {
    const auto found = headers.find(key);
    return found == headers.end() ? std::string() : found->second;
  }
};

Reply ToReply(const httplib::Result& result) {
  if (!result) {
    return Reply{};
  }
  return Reply{result->status, result->body, result->headers};
}

class StubModeSink : public ModeSink {
 public:
  std::string Mode() override { return "mapping"; }
  std::string SwitchToLocalization() override { return {}; }
  std::string SwitchToMapping() override { return {}; }
  std::vector<std::string> ListMaps() override { return {}; }
  std::string SaveMap(const std::string&) override { return {}; }
  std::string DeleteMap(const std::string&) override { return {}; }
  void SetInitialPose(double, double, double) override {}
};

class HttpServer {
 public:
  HttpServer() {
    RegisterRoutes(server_, std::filesystem::path(UMEONIGIRI_WEBUI_DIR), map_, nav_, vision_,
                   mode_, params_);
    port_ = server_.bind_to_any_port("127.0.0.1");
    thread_ = std::thread([this] { server_.listen_after_bind(); });
    server_.wait_until_ready();
    client_ = std::make_unique<httplib::Client>("127.0.0.1", port_);
    client_->set_read_timeout(5, 0);
  }
  ~HttpServer() {
    server_.stop();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  HttpServer(const HttpServer&) = delete;
  HttpServer& operator=(const HttpServer&) = delete;

  StubVisionSource& vision() { return vision_; }
  int port() const { return port_; }
  Reply Get(const std::string& path) { return ToReply(client_->Get(path)); }
  Reply Post(const std::string& path, const std::string& body) {
    return ToReply(client_->Post(path, body, "application/json"));
  }
  std::string ReadStreamUntil(const std::string& path, const std::string& needle) {
    std::string received;
    client_->Get(path, [&received, &needle](const char* data, std::size_t length) {
      received.append(data, length);
      return received.find(needle) == std::string::npos;
    });
    return received;
  }

 private:
  httplib::Server server_;
  StubMapSource map_;
  StubNavSink nav_;
  StubVisionSource vision_;
  StubModeSink mode_;
  test::StubParamSource params_;
  int port_ = 0;
  std::thread thread_;
  std::unique_ptr<httplib::Client> client_;
};

TEST(VisionRoutesStatus, ServesStatusWithUrls) {
  HttpServer server;

  const Reply reply = server.Get("/api/vision");

  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(reply.Header("Content-Type"), "application/json");
  const json payload = json::parse(reply.body);
  EXPECT_TRUE(payload.at("monitor").get<bool>());
  EXPECT_EQ(payload.at("image_url").get<std::string>(), "/api/vision.jpg");
  EXPECT_EQ(payload.at("stream_url").get<std::string>(), "/api/vision.mjpg");
}

TEST(VisionRoutesFrame, ServesJpegWithNoStore) {
  HttpServer server;
  const std::string jpeg = std::string("\xff\xd8\xff") + "payload" + "\xff\xd9";
  server.vision().SetFrame(jpeg);

  const Reply reply = server.Get("/api/vision.jpg");

  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(reply.Header("Content-Type"), "image/jpeg");
  EXPECT_EQ(reply.Header("Cache-Control"), "no-store");
  EXPECT_EQ(reply.body, jpeg);
}

TEST(VisionRoutesFrame, NotFoundBeforeTheFirstFrame) {
  HttpServer server;

  const Reply reply = server.Get("/api/vision.jpg");

  EXPECT_EQ(reply.status, 404);
  EXPECT_TRUE(reply.body.empty());
}

TEST(VisionRoutesToggle, ReachesTheSourceAndIsReflectedInStatus) {
  HttpServer server;

  const Reply reply = server.Post("/api/vision", R"({"enabled": false})");

  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(json::parse(reply.body).at("monitor").get<bool>(), false);
  EXPECT_FALSE(server.vision().enabled());
  EXPECT_EQ(json::parse(server.Get("/api/vision").body).at("monitor").get<bool>(), false);
}

TEST(VisionRoutesToggle, RejectsNonBoolean) {
  HttpServer server;

  const Reply reply = server.Post("/api/vision", R"({"enabled": "true"})");

  EXPECT_EQ(reply.status, 400);
  EXPECT_TRUE(json::parse(reply.body).contains("error"));
  EXPECT_TRUE(server.vision().enabled());
}

TEST(VisionRoutesToggle, RejectsEmptyBody) {
  HttpServer server;

  const Reply reply = server.Post("/api/vision", "");

  EXPECT_EQ(reply.status, 400);
  EXPECT_TRUE(json::parse(reply.body).contains("error"));
}

TEST(VisionRoutesStream, IsNoContentWhileTheMonitorIsOff) {
  HttpServer server;
  server.vision().SetEnabled(false);

  const Reply reply = server.Get("/api/vision.mjpg");

  EXPECT_EQ(reply.status, 204);
}

TEST(VisionRoutesStream, PushesMultipartJpegFrames) {
  HttpServer server;
  server.vision().SetFrame(std::string("\xff\xd8\xff") + "frame" + "\xff\xd9");

  const std::string received = server.ReadStreamUntil("/api/vision.mjpg", "\xff\xd8\xff");

  EXPECT_NE(received.find("--meisterframe"), std::string::npos);
  EXPECT_NE(received.find("Content-Type: image/jpeg"), std::string::npos);
  EXPECT_NE(received.find("\xff\xd8\xff"), std::string::npos);
}

TEST(VisionRoutesStream, EnforcesMaxConcurrentStreamsAfterSequentialCloses) {
  HttpServer server;
  server.vision().SetFrame(std::string("\xff\xd8\xff") + "frame" + "\xff\xd9");

  // Open and close several streams first to ensure active_streams never underflows.
  for (int i = 0; i < 3; ++i) {
    const std::string received = server.ReadStreamUntil("/api/vision.mjpg", "\xff\xd8\xff");
    ASSERT_NE(received.find("\xff\xd8\xff"), std::string::npos);
  }

  constexpr int kMaxStreams = 8;
  std::atomic<int> active{0};
  std::atomic<bool> release{false};
  std::vector<std::thread> clients;
  clients.reserve(kMaxStreams);
  const int port = server.port();

  for (int i = 0; i < kMaxStreams; ++i) {
    clients.emplace_back([port, &active, &release] {
      httplib::Client cli("127.0.0.1", port);
      cli.set_read_timeout(5, 0);
      bool counted = false;
      cli.Get("/api/vision.mjpg", [&active, &release, &counted](const char*, std::size_t) {
        if (!counted) {
          counted = true;
          active.fetch_add(1, std::memory_order_relaxed);
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!release.load(std::memory_order_relaxed) &&
               std::chrono::steady_clock::now() < deadline) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
      });
    });
  }

  const auto wait_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (active.load(std::memory_order_relaxed) < kMaxStreams &&
         std::chrono::steady_clock::now() < wait_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(active.load(std::memory_order_relaxed), kMaxStreams);

  httplib::Client overflow_cli("127.0.0.1", port);
  overflow_cli.set_read_timeout(2, 0);
  const auto overflow = overflow_cli.Get("/api/vision.mjpg");
  release.store(true, std::memory_order_relaxed);
  for (auto& t : clients) {
    t.join();
  }

  ASSERT_TRUE(overflow);
  EXPECT_EQ(overflow->status, 503);
}

}  // namespace
}  // namespace umeonigiri_webnav
