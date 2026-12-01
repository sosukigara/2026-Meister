// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <thread>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/arm_routes.hpp"
#include "umeonigiri_webnav/http_app.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

class StubArmSink : public ArmSink {
 public:
  json Status() const override {
    return json{
        {"available", true},
        {"stop_on_detect", stop_on_detect_},
        {"state", state_},
        {"base_state", state_},
        {"active_target", "visual_object#1"},
        {"telemetry", json{{"picked_count", 1}, {"mission_total", 0}}},
        {"last_grasp_result", json{{"attached", true}, {"d_xy_mm", 0.05}}},
        {"updated_age_s", 0.1},
    };
  }

  std::string SetStopOnDetect(bool enabled) override {
    stop_on_detect_ = enabled;
    return "";
  }

  std::string Trigger() override {
    if (!trigger_error_.empty()) return trigger_error_;
    trigger_calls_++;
    state_ = "SEARCHING";
    return "";
  }

  std::string ResetSearch() override {
    if (!reset_error_.empty()) return reset_error_;
    reset_calls_++;
    state_ = "INIT_SCAN";
    return "";
  }

  std::string state_ = "MISSION_COMPLETE";
  bool stop_on_detect_ = true;
  std::string trigger_error_;
  std::string reset_error_;
  int trigger_calls_ = 0;
  int reset_calls_ = 0;
};

class ArmRoutesTest : public ::testing::Test {
 protected:
  void StartServer(ArmSink* sink) {
    ConfigureServer(server_);
    RegisterArmRoutes(server_, sink);
    port_ = server_.bind_to_any_port("127.0.0.1");
    ASSERT_GT(port_, 0);
    thread_ = std::thread([this] { server_.listen_after_bind(); });
    server_.wait_until_ready();
  }

  void TearDown() override {
    server_.stop();
    if (thread_.joinable()) thread_.join();
  }

  httplib::Server server_;
  std::thread thread_;
  int port_ = 0;
};

TEST_F(ArmRoutesTest, StatusAndControlSucceed) {
  StubArmSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto st = client.Get("/api/arm/status");
  ASSERT_TRUE(st);
  EXPECT_EQ(st->status, 200);
  const json body = json::parse(st->body);
  EXPECT_TRUE(body["available"].get<bool>());
  EXPECT_EQ(body["base_state"], "MISSION_COMPLETE");

  auto tr = client.Post("/api/arm/trigger", "{}", "application/json");
  ASSERT_TRUE(tr);
  EXPECT_EQ(tr->status, 200);
  EXPECT_EQ(stub.trigger_calls_, 1);
  EXPECT_EQ(json::parse(tr->body)["arm"]["base_state"], "SEARCHING");

  auto rs = client.Post("/api/arm/reset", "{}", "application/json");
  ASSERT_TRUE(rs);
  EXPECT_EQ(rs->status, 200);
  EXPECT_EQ(stub.reset_calls_, 1);
  EXPECT_EQ(json::parse(rs->body)["arm"]["base_state"], "INIT_SCAN");

  auto sod = client.Post("/api/arm/stop_on_detect", "{\"enabled\":false}", "application/json");
  ASSERT_TRUE(sod);
  EXPECT_EQ(sod->status, 200);
  EXPECT_FALSE(stub.stop_on_detect_);
  EXPECT_FALSE(json::parse(sod->body)["stop_on_detect"].get<bool>());
}

TEST_F(ArmRoutesTest, OfflineWhenSinkIsNull) {
  StartServer(nullptr);
  httplib::Client client("127.0.0.1", port_);

  auto st = client.Get("/api/arm/status");
  ASSERT_TRUE(st);
  EXPECT_EQ(st->status, 200);
  EXPECT_FALSE(json::parse(st->body)["available"].get<bool>());

  auto tr = client.Post("/api/arm/trigger", "{}", "application/json");
  ASSERT_TRUE(tr);
  EXPECT_EQ(tr->status, 503);
}

}  // namespace
}  // namespace umeonigiri_webnav
