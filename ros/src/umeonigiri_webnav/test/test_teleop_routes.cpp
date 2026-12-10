// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_app.hpp"
#include "umeonigiri_webnav/ports.hpp"
#include "umeonigiri_webnav/teleop_routes.hpp"
#include "umeonigiri_webnav/teleop_worker.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

class StubTeleopSink : public TeleopSink {
 public:
  json Status() const override {
    return json{
        {"available", true},
        {"active", active_},
        {"cmd", {{"vx", vx_}, {"wz", wz_}}},
        {"suspension",
         {{"mode", mode_},
          {"has_feedback", true},
          {"target",
           {{"rocker_left", rl_},
            {"rocker_right", rr_},
            {"bogie_left", bl_},
            {"bogie_right", br_}}},
          {"actual",
           {{"rocker_left", rl_},
            {"rocker_right", rr_},
            {"bogie_left", bl_},
            {"bogie_right", br_}}}}},
    };
  }

  std::string SetVelocity(double vx, double wz) override {
    vx_ = vx;
    wz_ = wz;
    active_ = (vx != 0.0 || wz != 0.0);
    return "";
  }

  void StopDrive() override {
    vx_ = 0.0;
    wz_ = 0.0;
    active_ = false;
    stop_calls_++;
  }

  std::string SetSuspension(double rocker_left, double rocker_right,
                            double bogie_left, double bogie_right,
                            const std::string& mode) override {
    rl_ = rocker_left;
    rr_ = rocker_right;
    bl_ = bogie_left;
    br_ = bogie_right;
    mode_ = mode;
    return "";
  }

  void ResetSuspension() override {
    rl_ = rr_ = bl_ = br_ = 0.0;
    reset_calls_++;
  }

  bool active_ = false;
  double vx_ = 0.0;
  double wz_ = 0.0;
  double rl_ = 0.0;
  double rr_ = 0.0;
  double bl_ = 0.0;
  double br_ = 0.0;
  std::string mode_ = "sync";
  int stop_calls_ = 0;
  int reset_calls_ = 0;
};

class TeleopRoutesTest : public ::testing::Test {
 protected:
  void StartServer(TeleopSink* sink) {
    ConfigureServer(server_);
    RegisterTeleopRoutes(server_, sink);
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

TEST_F(TeleopRoutesTest, DriveAndSuspensionRoutesSucceed) {
  StubTeleopSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto cmd = client.Post("/api/teleop/cmd", "{\"vx\":0.25,\"wz\":-0.4}", "application/json");
  ASSERT_TRUE(cmd);
  EXPECT_EQ(cmd->status, 200);
  EXPECT_DOUBLE_EQ(stub.vx_, 0.25);
  EXPECT_DOUBLE_EQ(stub.wz_, -0.4);
  EXPECT_TRUE(json::parse(cmd->body)["teleop"]["active"].get<bool>());

  auto stop = client.Post("/api/teleop/stop", "{}", "application/json");
  ASSERT_TRUE(stop);
  EXPECT_EQ(stop->status, 200);
  EXPECT_EQ(stub.stop_calls_, 1);
  EXPECT_FALSE(stub.active_);

  auto susp = client.Post(
      "/api/teleop/suspension",
      "{\"rocker_left\":0.2,\"rocker_right\":-0.2,\"bogie_left\":0.3,\"bogie_right\":0.1,"
      "\"mode\":\"differential\"}",
      "application/json");
  ASSERT_TRUE(susp);
  EXPECT_EQ(susp->status, 200);
  EXPECT_DOUBLE_EQ(stub.rl_, 0.2);
  EXPECT_DOUBLE_EQ(stub.rr_, -0.2);
  EXPECT_DOUBLE_EQ(stub.bl_, 0.3);
  EXPECT_DOUBLE_EQ(stub.br_, 0.1);
  EXPECT_EQ(stub.mode_, "differential");

  auto reset = client.Post("/api/teleop/suspension/reset", "{}", "application/json");
  ASSERT_TRUE(reset);
  EXPECT_EQ(reset->status, 200);
  EXPECT_EQ(stub.reset_calls_, 1);
  EXPECT_DOUBLE_EQ(stub.rl_, 0.0);
}

TEST_F(TeleopRoutesTest, RejectsInvalidPayloadsAndHandlesNullSink) {
  StubTeleopSink stub;
  StartServer(&stub);
  httplib::Client client("127.0.0.1", port_);

  auto bad_cmd = client.Post("/api/teleop/cmd", "{\"vx\":\"fast\"}", "application/json");
  ASSERT_TRUE(bad_cmd);
  EXPECT_EQ(bad_cmd->status, 400);

  auto bad_mode = client.Post(
      "/api/teleop/suspension",
      "{\"rocker_left\":0,\"rocker_right\":0,\"bogie_left\":0,\"bogie_right\":0,\"mode\":\"bad\"}",
      "application/json");
  ASSERT_TRUE(bad_mode);
  EXPECT_EQ(bad_mode->status, 400);
}

TEST_F(TeleopRoutesTest, OfflineWhenSinkIsNull) {
  StartServer(nullptr);
  httplib::Client client("127.0.0.1", port_);

  auto st = client.Get("/api/teleop/status");
  ASSERT_TRUE(st);
  EXPECT_EQ(st->status, 200);
  EXPECT_FALSE(json::parse(st->body)["available"].get<bool>());

  auto cmd = client.Post("/api/teleop/cmd", "{\"vx\":0.1,\"wz\":0.0}", "application/json");
  ASSERT_TRUE(cmd);
  EXPECT_EQ(cmd->status, 503);
}

TEST(TeleopWorkerTest, RepeatedHeartbeatsCancelAutonomyOnlyOnRisingEdge) {
  class CountingNavSink : public NavSink {
   public:
    json Status() const override { return json{{"state", "idle"}}; }
    void Submit(const std::vector<Waypoint>&) override {}
    void Cancel() override { ++cancel_calls; }
    int cancel_calls = 0;
  };
  class CountingCommandSink : public CommandSink {
   public:
    json Status() const override { return json{{"state", "idle"}}; }
    std::string Execute(const json&) override { return ""; }
    void Cancel() override { ++cancel_calls; }
    int cancel_calls = 0;
  };

  const bool did_init = !rclcpp::ok();
  if (did_init) {
    rclcpp::init(0, nullptr);
  }
  {
    auto node = std::make_shared<rclcpp::Node>("test_teleop_worker_rising_edge");
    CountingNavSink nav_sink;
    CountingCommandSink cmd_sink;
    TeleopWorker worker(&nav_sink, &cmd_sink, node);

    for (int i = 0; i < 5; ++i) {
      EXPECT_EQ(worker.SetVelocity(0.2, 0.0), "");
    }
    EXPECT_EQ(nav_sink.cancel_calls, 1);
    EXPECT_EQ(cmd_sink.cancel_calls, 1);

    worker.StopDrive();
    EXPECT_EQ(worker.SetVelocity(0.2, 0.0), "");
    EXPECT_EQ(nav_sink.cancel_calls, 2);
    EXPECT_EQ(cmd_sink.cancel_calls, 2);

    // Calling Stop() followed by SetVelocity/StopDrive must remain safe with reset publishers.
    worker.Stop();
    EXPECT_EQ(worker.SetVelocity(0.1, 0.0), "");
    worker.StopDrive();
  }
  if (did_init && rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

}  // namespace
}  // namespace umeonigiri_webnav
