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

  json ManualStatus() const override {
    return json{
        {"available", true},
        {"gate_ok", true},
        {"geometry_verified", true},
        {"feedback_ok", true},
        {"telemetry_ok", true},
        {"estop", false},
        {"auto_busy", false},
        {"auto_state", "SEARCHING"},
        {"moving", false},
        {"last_error", ""},
        {"joints_rad", json::array({0.0, 0.0, 0.0, 0.0})},
        {"gripper_m", 0.0},
        {"tcp_m", json::array({0.0, 0.0, 0.4})},
        {"geometry", json{{"l1", 0.286}}},
    };
  }

  std::string ManualApply(const json& target) override {
    if (!manual_error_.empty()) return manual_error_;
    last_manual_target_ = target;
    manual_apply_calls_++;
    return "";
  }

  std::string ManualStop() override {
    manual_stop_calls_++;
    return "";
  }

  std::string state_ = "MISSION_COMPLETE";
  bool stop_on_detect_ = true;
  std::string trigger_error_;
  std::string reset_error_;
  std::string manual_error_;
  json last_manual_target_ = json::object();
  int trigger_calls_ = 0;
  int reset_calls_ = 0;
  int manual_apply_calls_ = 0;
  int manual_stop_calls_ = 0;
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

  auto manual = client.Get("/api/arm/manual/status");
  ASSERT_TRUE(manual);
  EXPECT_EQ(manual->status, 200);
  EXPECT_FALSE(json::parse(manual->body)["available"].get<bool>());

  auto apply = client.Post("/api/arm/manual/apply",
                           "{\"x\":0.3,\"y\":0,\"z\":0.3,\"j4\":0,"
                           "\"gripper\":0.02,\"speed\":0.3}",
                           "application/json");
  ASSERT_TRUE(apply);
  EXPECT_EQ(apply->status, 503);

  auto stop = client.Post("/api/arm/manual/stop", "{}", "application/json");
  ASSERT_TRUE(stop);
  EXPECT_EQ(stop->status, 503);
}

TEST_F(ArmRoutesTest, ManualStatusApplyAndStop) {
  StubArmSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto st = client.Get("/api/arm/manual/status");
  ASSERT_TRUE(st);
  EXPECT_EQ(st->status, 200);
  const json status = json::parse(st->body);
  EXPECT_TRUE(status["gate_ok"].get<bool>());
  EXPECT_FALSE(status["moving"].get<bool>());

  const std::string body =
      "{\"x\":0.3,\"y\":0.1,\"z\":0.35,\"j4\":0.2,"
      "\"gripper\":0.02,\"speed\":0.25}";
  auto ap = client.Post("/api/arm/manual/apply", body, "application/json");
  ASSERT_TRUE(ap);
  EXPECT_EQ(ap->status, 200);
  EXPECT_EQ(stub.manual_apply_calls_, 1);
  EXPECT_NEAR(stub.last_manual_target_["x"].get<double>(), 0.3, 1e-9);
  EXPECT_NEAR(stub.last_manual_target_["j4"].get<double>(), 0.2, 1e-9);
  EXPECT_EQ(json::parse(ap->body)["status"], "accepted");

  auto stop = client.Post("/api/arm/manual/stop", "{}", "application/json");
  ASSERT_TRUE(stop);
  EXPECT_EQ(stop->status, 200);
  EXPECT_EQ(stub.manual_stop_calls_, 1);
}

TEST_F(ArmRoutesTest, ManualApplyValidatesInputAndConflicts) {
  StubArmSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto missing = client.Post("/api/arm/manual/apply", "{\"x\":0.3}", "application/json");
  ASSERT_TRUE(missing);
  EXPECT_EQ(missing->status, 400);

  auto fast = client.Post("/api/arm/manual/apply",
                          "{\"x\":0.3,\"y\":0,\"z\":0.3,\"j4\":0,"
                          "\"gripper\":0.0,\"speed\":1.5}",
                          "application/json");
  ASSERT_TRUE(fast);
  EXPECT_EQ(fast->status, 400);
  EXPECT_EQ(stub.manual_apply_calls_, 0);

  stub.manual_error_ = "geometry_verified=false のため手動アーム操作は無効です";
  auto rejected = client.Post("/api/arm/manual/apply",
                              "{\"x\":0.3,\"y\":0,\"z\":0.3,\"j4\":0,"
                              "\"gripper\":0.0,\"speed\":0.3}",
                              "application/json");
  ASSERT_TRUE(rejected);
  EXPECT_EQ(rejected->status, 409);
  EXPECT_EQ(stub.manual_apply_calls_, 0);
}

}  // namespace
}  // namespace umeonigiri_webnav
