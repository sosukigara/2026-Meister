// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/command_routes.hpp"
#include "umeonigiri_webnav/command_worker.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

class StubCommandSink : public CommandSink {
 public:
  json Status() const override {
    return json{
        {"state", state},
        {"message", message},
        {"raw_text", last_raw_text},
        {"intent", last_intent},
        {"nlu_tier", last_tier},
        {"step_index", 0},
        {"step_count", 1},
        {"current_action", current_action},
        {"progress", 0.0},
    };
  }

  std::string Execute(const json& payload) override {
    if (!next_error.empty()) {
      return next_error;
    }
    last_payload = payload;
    last_raw_text = payload.value("raw_text", "");
    last_intent = payload.value("intent", "");
    last_tier = payload.value("nlu_tier", "");
    state = (last_intent == "stop") ? "stopped" : "running";
    message = "accepted";
    current_action = last_intent;
    return "";
  }

  void Cancel() override {
    canceled = true;
    state = "canceled";
    message = "canceled";
    current_action.clear();
  }

  std::string state = "idle";
  std::string message = "待機中";
  std::string last_raw_text;
  std::string last_intent;
  std::string last_tier;
  std::string current_action;
  std::string next_error;
  json last_payload;
  bool canceled = false;
};

struct TestServer {
  httplib::Server server;
  std::thread thread;
  int port = 0;

  explicit TestServer(CommandSink* sink) {
    RegisterCommandRoutes(server, sink);
    port = server.bind_to_any_port("127.0.0.1");
    thread = std::thread([this] { server.listen_after_bind(); });
    server.wait_until_ready();
  }

  ~TestServer() {
    server.stop();
    if (thread.joinable()) thread.join();
  }
};

TEST(CommandParserTest, ParsesForwardAndBackwardMove) {
  std::vector<MotionStep> steps;
  bool is_stop = false;
  const json fwd = {
      {"intent", "move"},
      {"command", {{"action", "move"}, {"direction", "forward"}, {"linear_x_m", 2.0}, {"angular_z_deg", 0}}},
  };
  EXPECT_EQ(ParseCommandPayload(fwd, &steps, &is_stop), "");
  EXPECT_FALSE(is_stop);
  ASSERT_EQ(steps.size(), 1u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kLinear);
  EXPECT_DOUBLE_EQ(steps[0].value, 2.0);

  const json back = {
      {"intent", "move"},
      {"command", {{"action", "move"}, {"direction", "backward"}, {"linear_x_m", -0.5}, {"speed", "slow"}}},
  };
  EXPECT_EQ(ParseCommandPayload(back, &steps, &is_stop), "");
  ASSERT_EQ(steps.size(), 1u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kLinear);
  EXPECT_DOUBLE_EQ(steps[0].value, -0.5);
  EXPECT_EQ(steps[0].speed, "slow");
}

TEST(CommandParserTest, ParsesTurnAndCombinedDistance) {
  std::vector<MotionStep> steps;
  bool is_stop = false;
  const json turn = {
      {"intent", "move"},
      {"command", {{"action", "move"}, {"direction", "turn_right"}, {"angular_z_deg", -90.0}, {"distance_m", 1.0}}},
  };
  EXPECT_EQ(ParseCommandPayload(turn, &steps, &is_stop), "");
  EXPECT_FALSE(is_stop);
  ASSERT_EQ(steps.size(), 2u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kTurn);
  EXPECT_NEAR(steps[0].value, -M_PI / 2.0, 1e-6);
  EXPECT_EQ(steps[1].kind, MotionStep::Kind::kLinear);
  EXPECT_DOUBLE_EQ(steps[1].value, 1.0);
}

TEST(CommandParserTest, DecomposesLateralStrafeFor4WS) {
  std::vector<MotionStep> steps;
  bool is_stop = false;
  const json strafe = {
      {"intent", "move"},
      {"command", {{"action", "move"}, {"direction", "strafe_left"}, {"linear_y_m", 0.5}}},
  };
  EXPECT_EQ(ParseCommandPayload(strafe, &steps, &is_stop), "");
  ASSERT_EQ(steps.size(), 3u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kTurn);
  EXPECT_NEAR(steps[0].value, M_PI / 2.0, 1e-6);
  EXPECT_EQ(steps[1].kind, MotionStep::Kind::kLinear);
  EXPECT_DOUBLE_EQ(steps[1].value, 0.5);
  EXPECT_EQ(steps[2].kind, MotionStep::Kind::kTurn);
  EXPECT_NEAR(steps[2].value, -M_PI / 2.0, 1e-6);
}

TEST(CommandParserTest, ParsesSequenceStopAndGrasp) {
  std::vector<MotionStep> steps;
  bool is_stop = false;
  const json seq = {
      {"intent", "sequence"},
      {"commands", json::array({
                       {{"action", "move"}, {"direction", "forward"}, {"linear_x_m", 1.0}},
                       {{"action", "move"}, {"direction", "turn_left"}, {"angular_z_deg", 45.0}},
                       {{"action", "grasp"}},
                   })},
  };
  EXPECT_EQ(ParseCommandPayload(seq, &steps, &is_stop), "");
  EXPECT_FALSE(is_stop);
  ASSERT_EQ(steps.size(), 3u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kLinear);
  EXPECT_EQ(steps[1].kind, MotionStep::Kind::kTurn);
  EXPECT_EQ(steps[2].kind, MotionStep::Kind::kGrasp);

  const json stop = {{"intent", "stop"}, {"command", {{"action", "emergency_stop"}}}};
  EXPECT_EQ(ParseCommandPayload(stop, &steps, &is_stop), "");
  EXPECT_TRUE(is_stop);
  EXPECT_TRUE(steps.empty());
}

TEST(CommandParserTest, ParsesWaitAndGotoWaypointAndDiagonal) {
  std::vector<MotionStep> steps;
  bool is_stop = false;

  const json wait_cmd = {
      {"intent", "wait"},
      {"command", {{"action", "wait"}, {"duration_s", 5.0}}},
  };
  EXPECT_EQ(ParseCommandPayload(wait_cmd, &steps, &is_stop), "");
  EXPECT_FALSE(is_stop);
  ASSERT_EQ(steps.size(), 1u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kWait);
  EXPECT_DOUBLE_EQ(steps[0].value, 5.0);

  const json long_wait = {
      {"intent", "wait"},
      {"command", {{"action", "wait"}, {"duration_s", 999.0}}},
  };
  EXPECT_EQ(ParseCommandPayload(long_wait, &steps, &is_stop), "");
  ASSERT_EQ(steps.size(), 1u);
  EXPECT_DOUBLE_EQ(steps[0].value, 30.0);

  const json wp_cmd = {
      {"intent", "navigate"},
      {"command", {{"action", "goto_waypoint"}, {"x", 1.5}, {"y", -2.0}, {"yaw_deg", 90.0}, {"label", "原点"}}},
  };
  EXPECT_EQ(ParseCommandPayload(wp_cmd, &steps, &is_stop), "");
  ASSERT_EQ(steps.size(), 1u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kNavigate);
  EXPECT_DOUBLE_EQ(steps[0].x, 1.5);
  EXPECT_DOUBLE_EQ(steps[0].y, -2.0);
  EXPECT_NEAR(steps[0].yaw, M_PI / 2.0, 1e-6);

  const json bad_wp = {
      {"intent", "navigate"},
      {"command", {{"action", "goto_waypoint"}, {"x", 5000.0}, {"y", 0.0}}},
  };
  EXPECT_FALSE(ParseCommandPayload(bad_wp, &steps, &is_stop).empty());

  const json diag_back = {
      {"intent", "move"},
      {"command", {{"action", "move"}, {"direction", "diag_back_left"}, {"angular_z_deg", -45.0}, {"linear_x_m", -0.5}}},
  };
  EXPECT_EQ(ParseCommandPayload(diag_back, &steps, &is_stop), "");
  ASSERT_EQ(steps.size(), 2u);
  EXPECT_EQ(steps[0].kind, MotionStep::Kind::kTurn);
  EXPECT_NEAR(steps[0].value, -M_PI / 4.0, 1e-6);
  EXPECT_EQ(steps[1].kind, MotionStep::Kind::kLinear);
  EXPECT_DOUBLE_EQ(steps[1].value, -0.5);

  const json dup_dist = {
      {"intent", "move"},
      {"command", {{"action", "move"}, {"direction", "diag_back_left"}, {"angular_z_deg", -45.0}, {"linear_x_m", -0.5}, {"distance_m", 0.5}}},
  };
  EXPECT_EQ(ParseCommandPayload(dup_dist, &steps, &is_stop), "");
  ASSERT_EQ(steps.size(), 2u);
  EXPECT_DOUBLE_EQ(steps[1].value, -0.5);
}

TEST(CommandParserTest, ClampsSafetyLimitsAndRejectsUnknown) {
  std::vector<MotionStep> steps;
  bool is_stop = false;
  const json extreme = {
      {"intent", "move"},
      {"command", {{"action", "move"}, {"linear_x_m", 999.0}}},
  };
  EXPECT_EQ(ParseCommandPayload(extreme, &steps, &is_stop), "");
  ASSERT_EQ(steps.size(), 1u);
  EXPECT_DOUBLE_EQ(steps[0].value, 10.0);

  const json unknown = {{"intent", "unknown"}, {"command", nullptr}};
  EXPECT_FALSE(ParseCommandPayload(unknown, &steps, &is_stop).empty());
}

TEST(CommandParserTest, SpeedAndAngleHelpersRespectLimits) {
  EXPECT_NEAR(NormalizeAngleRad(3.5 * M_PI), -0.5 * M_PI, 1e-9);
  const double huge_norm = NormalizeAngleRad(1e308);
  EXPECT_TRUE(std::isfinite(huge_norm));
  EXPECT_GE(huge_norm, -M_PI);
  EXPECT_LE(huge_norm, M_PI);
  EXPECT_GT(ComputeLinearSpeed(1.0, "normal", false), 0.0);
  EXPECT_LT(ComputeLinearSpeed(1.0, "normal", true), 0.0);
  EXPECT_LT(ComputeLinearSpeed(1.0, "slow", false), ComputeLinearSpeed(1.0, "fast", false));
  EXPECT_GT(ComputeAngularSpeed(1.0, "normal"), 0.0);
  EXPECT_LT(ComputeAngularSpeed(-1.0, "normal"), 0.0);
  // Real FOC limits: 0.17 m/s wheel cap and 0.45 rad/s angular cap.
  EXPECT_LE(std::abs(ComputeLinearSpeed(10.0, "fast", false)), 0.17 + 1e-9);
  EXPECT_LE(std::abs(ComputeAngularSpeed(10.0, "fast")), 0.45 + 1e-9);
}

TEST(CommandRoutesTest, ExecutesAndCancelsViaHttp) {
  StubCommandSink sink;
  TestServer srv(&sink);
  httplib::Client cli("127.0.0.1", srv.port);

  auto st = cli.Get("/api/command/status");
  ASSERT_TRUE(st);
  EXPECT_EQ(st->status, 200);
  EXPECT_EQ(json::parse(st->body)["state"], "idle");

  const json req_body = {
      {"intent", "move"},
      {"raw_text", "2メートル前に進んで"},
      {"nlu_tier", "semantic"},
      {"command", {{"action", "move"}, {"direction", "forward"}, {"linear_x_m", 2.0}}},
  };
  auto post = cli.Post("/api/command", req_body.dump(), "application/json");
  ASSERT_TRUE(post);
  EXPECT_EQ(post->status, 200);
  EXPECT_EQ(json::parse(post->body)["status"], "accepted");
  EXPECT_EQ(sink.last_raw_text, "2メートル前に進んで");
  EXPECT_EQ(sink.last_tier, "semantic");

  auto cancel = cli.Post("/api/command/cancel", "", "application/json");
  ASSERT_TRUE(cancel);
  EXPECT_EQ(cancel->status, 200);
  EXPECT_TRUE(sink.canceled);
}

TEST(CommandRoutesTest, RejectsInvalidJsonAndUnavailableSink) {
  StubCommandSink sink;
  TestServer srv(&sink);
  httplib::Client cli("127.0.0.1", srv.port);

  auto bad = cli.Post("/api/command", "{broken", "application/json");
  ASSERT_TRUE(bad);
  EXPECT_EQ(bad->status, 400);

  TestServer null_srv(nullptr);
  httplib::Client null_cli("127.0.0.1", null_srv.port);
  auto unavail = null_cli.Post("/api/command", "{}", "application/json");
  ASSERT_TRUE(unavail);
  EXPECT_EQ(unavail->status, 503);
}

TEST(CommandWorkerTest, IdleCancelDoesNotClobberStateOrSleep) {
  const bool did_init = !rclcpp::ok();
  if (did_init) {
    rclcpp::init(0, nullptr);
  }
  {
    auto node = std::make_shared<rclcpp::Node>("test_command_worker_idle_cancel");
    CommandWorker worker(nullptr, nullptr, node);
    ASSERT_EQ(worker.Status().at("state"), "idle");

    const auto started = std::chrono::steady_clock::now();
    for (int i = 0; i < 5; ++i) {
      worker.Cancel();
    }
    const auto elapsed = std::chrono::steady_clock::now() - started;

    EXPECT_EQ(worker.Status().at("state"), "idle");
    EXPECT_LT(elapsed, std::chrono::milliseconds(50));
  }
  if (did_init && rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

TEST(CommandParserTest, RejectsExcessiveSequenceLength) {
  json steps_arr = json::array();
  for (int i = 0; i < 65; ++i) {
    steps_arr.push_back(json{{"action", "wait"}, {"duration_s", 1.0}});
  }
  std::vector<MotionStep> steps;
  bool is_stop = false;
  EXPECT_FALSE(
      ParseCommandPayload(json{{"intent", "sequence"}, {"commands", steps_arr}}, &steps, &is_stop)
          .empty());
}

TEST(CommandWorkerTest, StopCommandUpdatesStateAtomicallyAndCancelsNav) {
  class CountingNavSink : public NavSink {
   public:
    json Status() const override { return json{{"state", "idle"}}; }
    void Submit(const std::vector<Waypoint>&) override {}
    void Cancel() override { ++cancel_calls; }
    int cancel_calls = 0;
  };

  const bool did_init = !rclcpp::ok();
  if (did_init) {
    rclcpp::init(0, nullptr);
  }
  {
    auto node = std::make_shared<rclcpp::Node>("test_command_worker_stop_atomic");
    CountingNavSink nav_sink;
    CommandWorker worker(&nav_sink, nullptr, node);
    const std::string err = worker.Execute(json{
        {"intent", "stop"},
        {"raw_text", "止まれ"},
        {"confidence", 1.0},
        {"command", {{"action", "emergency_stop"}}},
    });
    EXPECT_EQ(err, "");
    EXPECT_EQ(nav_sink.cancel_calls, 1);
    const json st = worker.Status();
    EXPECT_EQ(st.at("state"), "stopped");
    EXPECT_EQ(st.at("intent"), "stop");
  }
  if (did_init && rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

TEST(CommandRoutes, PostCommandDisarmsGamepadAndStopsTeleop) {
  class StubTeleop : public TeleopSink {
   public:
    json Status() const override { return json{{"available", true}, {"active", false}}; }
    std::string SetVelocity(double, double) override { return ""; }
    void StopDrive() override { ++stop_calls; }
    std::string SetSuspension(double, double, double, double, const std::string&) override {
      return "";
    }
    void ResetSuspension() override {}
    int stop_calls = 0;
  };
  class StubGamepad : public GamepadSink {
   public:
    json Status() const override { return json{{"available", true}, {"enabled", enabled}}; }
    bool SetEnabled(bool e) override {
      enabled = e;
      if (!e) ++disarm_calls;
      return true;
    }
    void Heartbeat() override {}
    void SetSpeedLimits(double, double) override {}
    bool enabled = true;
    int disarm_calls = 0;
  };

  StubCommandSink cmd;
  StubTeleop teleop;
  StubGamepad gamepad;
  httplib::Server server;
  RegisterCommandRoutes(server, &cmd, &teleop, &gamepad);
  const int port = server.bind_to_any_port("127.0.0.1");
  ASSERT_GT(port, 0);
  std::thread th([&] { server.listen_after_bind(); });

  httplib::Client cli("127.0.0.1", port);
  auto res = cli.Post("/api/command", R"({"intent":"stop","command":{"action":"emergency_stop"}})",
                      "application/json");
  server.stop();
  th.join();

  ASSERT_TRUE(res != nullptr);
  EXPECT_EQ(res->status, 200);
  EXPECT_FALSE(gamepad.enabled);
  EXPECT_EQ(gamepad.disarm_calls, 1);
  EXPECT_EQ(teleop.stop_calls, 1);
}

}  // namespace
}  // namespace umeonigiri_webnav
