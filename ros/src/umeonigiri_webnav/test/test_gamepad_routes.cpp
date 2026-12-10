// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <string>
#include <thread>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include <limits>

#include "umeonigiri_webnav/gamepad_routes.hpp"
#include "umeonigiri_webnav/gamepad_worker.hpp"
#include "umeonigiri_webnav/http_app.hpp"
#include "umeonigiri_webnav/ports.hpp"
#include "umeonigiri_webnav/teleop_worker.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

class StubGamepadSink : public GamepadSink {
 public:
  json Status() const override {
    return json{
        {"available", true},
        {"connected", connected},
        {"enabled", enabled},
        {"device", device},
        {"name", connected ? "Test Pad" : ""},
        {"mapping", {{"max_vx", max_vx}, {"max_wz", max_wz}}},
    };
  }

  bool SetEnabled(bool value) override {
    if (value && !connected) return false;
    enabled = value;
    return true;
  }

  void Heartbeat() override { ++heartbeats; }

  void SetSpeedLimits(double vx, double wz) override {
    max_vx = vx;
    max_wz = wz;
    ++limit_calls;
  }

  bool connected = true;
  bool enabled = false;
  std::string device = "/dev/input/js0";
  double max_vx = 0.20;
  double max_wz = 0.60;
  int heartbeats = 0;
  int limit_calls = 0;
};

class GamepadRoutesTest : public ::testing::Test {
 protected:
  void StartServer(GamepadSink* sink) {
    ConfigureServer(server_);
    RegisterGamepadRoutes(server_, sink);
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

TEST_F(GamepadRoutesTest, StatusReportsConnectionAndArming) {
  StubGamepadSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto status = client.Get("/api/teleop/gamepad");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->status, 200);
  const json body = json::parse(status->body);
  EXPECT_TRUE(body["available"].get<bool>());
  EXPECT_TRUE(body["connected"].get<bool>());
  EXPECT_FALSE(body["enabled"].get<bool>());
  EXPECT_EQ(body["name"].get<std::string>(), "Test Pad");

  auto enable = client.Post("/api/teleop/gamepad/enable", "{\"enabled\":true}",
                            "application/json");
  ASSERT_TRUE(enable);
  EXPECT_EQ(enable->status, 200);
  EXPECT_TRUE(stub.enabled);
  EXPECT_TRUE(json::parse(enable->body)["enabled"].get<bool>());

  auto disable = client.Post("/api/teleop/gamepad/enable", "{\"enabled\":false}",
                             "application/json");
  ASSERT_TRUE(disable);
  EXPECT_EQ(disable->status, 200);
  EXPECT_FALSE(stub.enabled);
}

TEST_F(GamepadRoutesTest, ArmingFailsWhenControllerIsDisconnected) {
  StubGamepadSink stub;
  stub.connected = false;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto enable = client.Post("/api/teleop/gamepad/enable", "{\"enabled\":true}",
                            "application/json");
  ASSERT_TRUE(enable);
  EXPECT_EQ(enable->status, 409);
  EXPECT_FALSE(json::parse(enable->body)["gamepad"]["connected"].get<bool>());
  EXPECT_FALSE(stub.enabled);
}

TEST_F(GamepadRoutesTest, HeartbeatReachesSink) {
  StubGamepadSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto beat = client.Post("/api/teleop/gamepad/heartbeat", "{}", "application/json");
  ASSERT_TRUE(beat);
  EXPECT_EQ(beat->status, 200);
  EXPECT_EQ(stub.heartbeats, 1);
}

TEST_F(GamepadRoutesTest, SpeedLimitsAreValidatedAndClamped) {
  StubGamepadSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto limits = client.Post("/api/teleop/gamepad/limits",
                            "{\"max_vx\":0.30,\"max_wz\":1.20}", "application/json");
  ASSERT_TRUE(limits);
  EXPECT_EQ(limits->status, 200);
  EXPECT_DOUBLE_EQ(stub.max_vx, 0.30);
  EXPECT_DOUBLE_EQ(stub.max_wz, 1.20);
  EXPECT_EQ(stub.limit_calls, 1);

  auto clamped = client.Post("/api/teleop/gamepad/limits",
                             "{\"max_vx\":9.0,\"max_wz\":9.0}", "application/json");
  ASSERT_TRUE(clamped);
  EXPECT_EQ(clamped->status, 200);
  EXPECT_DOUBLE_EQ(stub.max_vx, kTeleopMaxLinearMps);
  EXPECT_DOUBLE_EQ(stub.max_wz, kTeleopMaxAngularRadS);

  auto bad = client.Post("/api/teleop/gamepad/limits",
                         "{\"max_vx\":0.0,\"max_wz\":\"fast\"}", "application/json");
  ASSERT_TRUE(bad);
  EXPECT_EQ(bad->status, 400);
  EXPECT_EQ(stub.limit_calls, 2);
}

TEST_F(GamepadRoutesTest, RejectsMalformedEnablePayload) {
  StubGamepadSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto bad = client.Post("/api/teleop/gamepad/enable", "{\"enabled\":\"yes\"}",
                         "application/json");
  ASSERT_TRUE(bad);
  EXPECT_EQ(bad->status, 400);
  EXPECT_FALSE(stub.enabled);
}

TEST_F(GamepadRoutesTest, OfflineWhenSinkIsNull) {
  StartServer(nullptr);
  httplib::Client client("127.0.0.1", port_);

  auto status = client.Get("/api/teleop/gamepad");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->status, 200);
  EXPECT_FALSE(json::parse(status->body)["available"].get<bool>());

  auto enable = client.Post("/api/teleop/gamepad/enable", "{\"enabled\":true}",
                            "application/json");
  ASSERT_TRUE(enable);
  EXPECT_EQ(enable->status, 503);
}

TEST(GamepadWorkerUnit, UnarmedHeartbeatIsNegativeOneAndNonFiniteLimitsClampToZero) {
  GamepadWorker worker(nullptr);
  const json initial = worker.Status();
  EXPECT_EQ(initial.at("heartbeat_ms").get<int>(), -1);

  worker.SetSpeedLimits(std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::infinity());
  const json after = worker.Status();
  EXPECT_DOUBLE_EQ(after.at("mapping").at("max_vx").get<double>(), 0.0);
  EXPECT_DOUBLE_EQ(after.at("mapping").at("max_wz").get<double>(), 0.0);
}

}  // namespace
}  // namespace umeonigiri_webnav
