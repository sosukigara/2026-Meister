// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <atomic>
#include <filesystem>
#include <string>
#include <thread>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/rosbag_routes.hpp"

namespace umeonigiri_webnav {
namespace {

using json = nlohmann::json;

class FakeRosbagSink : public RosbagSink {
 public:
  json Status() const override {
    return json{
        {"available", true},
        {"recording", recording},
        {"bag_dir", "/tmp/ROSBAG"},
        {"active_bag", active_bag},
        {"elapsed_sec", recording ? 3.5 : 0.0},
        {"size_bytes", recording ? 4096 : last_size},
        {"last_bag", last_bag},
        {"last_error", ""},
    };
  }

  std::string Start(const std::string& label) override {
    if (recording) return "already recording";
    recording = true;
    active_bag = label.empty() ? "meister_test" : ("meister_" + label);
    return "";
  }

  std::string Stop() override {
    if (!recording) return "not recording";
    recording = false;
    last_bag = active_bag;
    last_size = 8192;
    active_bag.clear();
    return "";
  }

  bool recording = false;
  std::string active_bag;
  std::string last_bag;
  int last_size = 0;
};

struct TestServer {
  httplib::Server server;
  std::thread thread;
  int port = 0;

  explicit TestServer(RosbagSink* sink) {
    RegisterRosbagRoutes(server, sink);
    port = server.bind_to_any_port("127.0.0.1");
    thread = std::thread([this] { server.listen_after_bind(); });
    server.wait_until_ready();
  }

  ~TestServer() {
    server.stop();
    if (thread.joinable()) thread.join();
  }
};

TEST(RosbagRoutes, ReportsOfflineWhenSinkNull) {
  TestServer srv(nullptr);
  httplib::Client cli("127.0.0.1", srv.port);

  auto status = cli.Get("/api/rosbag/status");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->status, 200);
  const json body = json::parse(status->body);
  EXPECT_FALSE(body.at("available").get<bool>());
  EXPECT_FALSE(body.at("recording").get<bool>());

  auto start = cli.Post("/api/rosbag/start", "{}", "application/json");
  ASSERT_TRUE(start);
  EXPECT_EQ(start->status, 503);
}

TEST(RosbagRoutes, StartStopAndConflictLifecycle) {
  FakeRosbagSink sink;
  TestServer srv(&sink);
  httplib::Client cli("127.0.0.1", srv.port);

  auto start = cli.Post("/api/rosbag/start", R"({"name":"patrol"})", "application/json");
  ASSERT_TRUE(start);
  EXPECT_EQ(start->status, 200);
  const json started = json::parse(start->body);
  EXPECT_EQ(started.at("status"), "recording");
  EXPECT_EQ(started.at("rosbag").at("active_bag"), "meister_patrol");

  auto duplicate = cli.Post("/api/rosbag/start", "{}", "application/json");
  ASSERT_TRUE(duplicate);
  EXPECT_EQ(duplicate->status, 409);

  auto stop = cli.Post("/api/rosbag/stop", "{}", "application/json");
  ASSERT_TRUE(stop);
  EXPECT_EQ(stop->status, 200);
  const json stopped = json::parse(stop->body);
  EXPECT_EQ(stopped.at("status"), "stopped");
  EXPECT_EQ(stopped.at("rosbag").at("last_bag"), "meister_patrol");

  auto stop_again = cli.Post("/api/rosbag/stop", "{}", "application/json");
  ASSERT_TRUE(stop_again);
  EXPECT_EQ(stop_again->status, 409);
}

}  // namespace
}  // namespace umeonigiri_webnav
