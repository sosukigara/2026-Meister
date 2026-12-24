// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/estop_routes.hpp"
#include "umeonigiri_webnav/estop_worker.hpp"
#include <rclcpp/rclcpp.hpp>
#include "umeonigiri_webnav/http_app.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

class StubEstopSink : public EstopSink {
 public:
  json Status() const override {
    return json{{"engaged", engaged_},
                {"foc_arm_available", true},
                {"foc_stop_available", true},
                {"last_action", last_action_},
                {"last_error", last_error_}};
  }
  std::string Engage() override {
    engaged_ = true;
    last_action_ = "engage";
    return engage_error_;
  }
  std::string Release() override {
    engaged_ = false;
    last_action_ = "release";
    return "";
  }
  std::string FocArm() override {
    ++arm_calls_;
    return arm_error_;
  }
  std::string FocStop() override {
    ++stop_calls_;
    return stop_error_;
  }

  bool engaged_ = false;
  int arm_calls_ = 0;
  int stop_calls_ = 0;
  std::string last_action_;
  std::string last_error_;
  std::string engage_error_;
  std::string arm_error_;
  std::string stop_error_;
};

class CountingNav : public NavSink {
 public:
  json Status() const override { return json::object(); }
  void Submit(const std::vector<Waypoint>&) override {}
  void Cancel() override { ++cancels_; }
  int cancels_ = 0;
};

class CountingCommand : public CommandSink {
 public:
  json Status() const override { return json::object(); }
  std::string Execute(const json&) override { return ""; }
  void Cancel() override { ++cancels_; }
  int cancels_ = 0;
};

class CountingTeleop : public TeleopSink {
 public:
  json Status() const override { return json::object(); }
  std::string SetVelocity(double, double) override { return ""; }
  void StopDrive() override { ++stops_; }
  std::string SetSuspension(double, double, double, double, const std::string&) override {
    return "";
  }
  void ResetSuspension() override {}
  int stops_ = 0;
};

class CountingGamepad : public GamepadSink {
 public:
  json Status() const override { return json::object(); }
  bool SetEnabled(bool enabled) override {
    enabled_ = enabled;
    ++sets_;
    return true;
  }
  void Heartbeat() override {}
  void SetSpeedLimits(double, double) override {}
  bool enabled_ = true;
  int sets_ = 0;
};

class EstopRoutesTest : public ::testing::Test {
 protected:
  void StartServer(EstopSink* estop) {
    ConfigureServer(server_);
    RegisterEstopRoutes(server_, estop);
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

TEST_F(EstopRoutesTest, EngageCallsSinkAndReportsEngaged) {
  StubEstopSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto res = client.Post("/api/estop", "{\"engage\":true}", "application/json");
  ASSERT_TRUE(res);
  EXPECT_EQ(res->status, 200);
  EXPECT_TRUE(stub.engaged_);
  EXPECT_EQ(stub.last_action_, "engage");
}

TEST_F(EstopRoutesTest, ReleaseAndFocArmStopRespondWithErrors) {
  StubEstopSink stub;
  stub.arm_error_ = "E-STOP is active";
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto arm = client.Post("/api/foc/arm", "{}", "application/json");
  ASSERT_TRUE(arm);
  EXPECT_EQ(arm->status, 409);
  EXPECT_EQ(stub.arm_calls_, 1);

  stub.arm_error_.clear();
  auto arm_ok = client.Post("/api/foc/arm", "{}", "application/json");
  ASSERT_TRUE(arm_ok);
  EXPECT_EQ(arm_ok->status, 200);

  auto stop = client.Post("/api/foc/stop", "{}", "application/json");
  ASSERT_TRUE(stop);
  EXPECT_EQ(stop->status, 200);

  auto release = client.Post("/api/estop", "{\"engage\":false}", "application/json");
  ASSERT_TRUE(release);
  EXPECT_EQ(release->status, 200);
  EXPECT_FALSE(stub.engaged_);
}

TEST_F(EstopRoutesTest, RejectsMalformedBodyAndReportsUnavailable) {
  StubEstopSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto bad = client.Post("/api/estop", "{\"engage\":\"yes\"}", "application/json");
  ASSERT_TRUE(bad);
  EXPECT_EQ(bad->status, 400);

  auto status = client.Get("/api/estop");
  ASSERT_TRUE(status);
  EXPECT_EQ(status->status, 200);
  EXPECT_TRUE(json::parse(status->body)["available"].get<bool>());
}

TEST_F(EstopRoutesTest, OfflineWhenSinkIsNull) {
  StartServer(nullptr);
  httplib::Client client("127.0.0.1", port_);
  auto status = client.Get("/api/estop");
  ASSERT_TRUE(status);
  EXPECT_FALSE(json::parse(status->body)["available"].get<bool>());
  auto engage = client.Post("/api/estop", "{\"engage\":true}", "application/json");
  ASSERT_TRUE(engage);
  EXPECT_EQ(engage->status, 503);
}

TEST_F(EstopRoutesTest, EngageReportsWarningButStillReturnsEngaged) {
  StubEstopSink stub;
  stub.engage_error_ = "FOC service /foc/stop not available";
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto res = client.Post("/api/estop", "{\"engage\":true}", "application/json");
  ASSERT_TRUE(res);
  EXPECT_EQ(res->status, 200);
  const json body = json::parse(res->body);
  EXPECT_EQ(body["status"], "engaged");
  EXPECT_EQ(body["warning"], "FOC service /foc/stop not available");
}

TEST(EstopWorkerTest, EngageHaltsEveryMotionSink) {
  const bool did_init = !rclcpp::ok();
  if (did_init) {
    rclcpp::init(0, nullptr);
  }
  {
    auto node = std::make_shared<rclcpp::Node>("test_estop_worker");
    CountingNav nav;
    CountingCommand command;
    CountingTeleop teleop;
    CountingGamepad gamepad;
    EstopWorker worker(node, &nav, &command, &teleop, &gamepad);
    worker.Start();
    worker.Engage();
    EXPECT_EQ(nav.cancels_, 1);
    EXPECT_EQ(command.cancels_, 1);
    EXPECT_EQ(teleop.stops_, 1);
    EXPECT_EQ(gamepad.sets_, 1);
    EXPECT_FALSE(gamepad.enabled_);
    EXPECT_TRUE(json::parse(worker.Status().dump())["engaged"].get<bool>());
    worker.Release();
    EXPECT_FALSE(json::parse(worker.Status().dump())["engaged"].get<bool>());
    worker.Stop();
  }
  if (did_init && rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

}  // namespace
}  // namespace umeonigiri_webnav
