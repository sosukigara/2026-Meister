// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/rosbag_routes.hpp"
#include "umeonigiri_webnav/rosbag_worker.hpp"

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

TEST(RosbagWorker, AutoTopicFilterKeepsOperationalAndDropsBloat) {
  const std::regex sim_exclude(RosbagWorker::BuildExcludeRegex(/*sim_mode=*/true));
  const std::regex real_exclude(RosbagWorker::BuildExcludeRegex(/*sim_mode=*/false));

  const std::vector<std::string> keep_both = {
      "/scan",
      "/odom",
      "/tf",
      "/tf_static",
      "/imu/data",
      "/esp32/state",
      "/foc/wheel_states",
      "/cmd_vel",
      "/cmd_vel_nav",
      "/map",
      "/pose",
      "/plan",
      "/local_costmap/costmap",
      "/global_costmap/costmap",
      "/exact_path_tracker/telemetry",
      "/navigate_to_pose/_action/status",
      "/navigate_through_poses/_action/status",
      "/follow_path/_action/status",
      "/detections",
      "/detection_image/compressed",
      "/arm_camera/image_raw/compressed",
      "/arm_camera/camera_info",
      "/joint_states",
      "/auto_grasp/state",
      "/auto_grasp/telemetry",
      "/auto_grasp/grasp_result",
      "/diagnostics",
      "/rosout",
  };
  for (const auto& topic : keep_both) {
    EXPECT_FALSE(std::regex_search(topic, sim_exclude)) << "sim dropped: " << topic;
    EXPECT_FALSE(std::regex_search(topic, real_exclude)) << "real dropped: " << topic;
  }

  const std::vector<std::string> drop_both = {
      "/arm_camera/image_raw",
      "/detection_image",
      "/grasp_image",
      "/slam_toolbox/transition_event",
      "/parameter_events",
      "/model/umeonigiri_bot/joint_states",
      "/map_metadata",
      "/local_costmap/costmap_raw",
      "/local_costmap/costmap_raw_updates",
      "/local_costmap/published_footprint",
      "/global_costmap/published_footprint",
      "/global_costmap/obstacle_layer_raw",
      "/global_costmap/static_layer_updates",
      "/slam_toolbox/graph_visualization",
      "/auto_grasp/markers",
      "/gz/chassis/wheel_fl/cmd_vel",
      "/gz/chassis/steer_fl/cmd_pos",
      "/gz/arm/virtual_joint1/cmd_pos",
      "/gz/arm/joint_states",
      "/gz/arm/detach/grasp_red_can",
      "/gz/world/poses",
      "/planning_scene",
      "/rviz_visual_tools",
      "/follow_path/_action/feedback",
      "/navigate_to_pose/_action/send_goal",
      "/rosbag2_recorder/status",
  };
  for (const auto& topic : drop_both) {
    EXPECT_TRUE(std::regex_search(topic, sim_exclude)) << "sim kept bloat: " << topic;
    EXPECT_TRUE(std::regex_search(topic, real_exclude)) << "real kept bloat: " << topic;
  }

  // Sim keeps /clock and target ground-truth poses; real hardware excludes /clock and any /gz/* topics.
  EXPECT_FALSE(std::regex_search(std::string("/clock"), sim_exclude));
  EXPECT_FALSE(std::regex_search(std::string("/gz/model/grasp_red_can/pose"), sim_exclude));
  EXPECT_TRUE(std::regex_search(std::string("/clock"), real_exclude));
  EXPECT_TRUE(std::regex_search(std::string("/gz/model/grasp_red_can/pose"), real_exclude));
}

TEST(RosbagWorker, BuildRecordArgsOmitsHiddenTopicsFlag) {
  const auto args = RosbagWorker::BuildRecordArgs("/tmp/ROSBAG/meister_real_test", false);
  EXPECT_EQ(std::find(args.begin(), args.end(), "--include-hidden-topics"), args.end());
  EXPECT_EQ(std::find(args.begin(), args.end(), "-a"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "--all-topics"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "-s"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "mcap"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "--storage-preset-profile"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "zstd_fast"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "--disable-keyboard-controls"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "--custom-data"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "mode=real"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "--exclude-regex"), args.end());
}

TEST(RosbagRoutes, RejectsNonObjectJsonBody) {
  FakeRosbagSink sink;
  TestServer srv(&sink);
  httplib::Client cli("127.0.0.1", srv.port);
  auto res = cli.Post("/api/rosbag/start", "[]", "application/json");
  ASSERT_TRUE(res);
  EXPECT_EQ(res->status, 400);
}

TEST(RosbagWorker, ResolveDefaultBagRootFindsRenamedLaunchScript) {
  const auto tmp_root =
      std::filesystem::temp_directory_path() /
      ("meister_rosbag_root_test_" +
       std::string(testing::UnitTest::GetInstance()->current_test_info()->name()));
  std::error_code ec;
  std::filesystem::remove_all(tmp_root, ec);
  const auto pkg_share =
      tmp_root / "ros" / "install" / "umeonigiri_webnav" / "share" / "umeonigiri_webnav";
  std::filesystem::create_directories(pkg_share / "launch");
  {
    std::ofstream marker(tmp_root / "launch");
    marker << "#!/bin/bash\n";
  }
  const auto resolved = RosbagWorker::ResolveDefaultBagRoot(pkg_share);
  EXPECT_EQ(resolved, std::filesystem::weakly_canonical(tmp_root) / "ROSBAG");
  std::filesystem::remove_all(tmp_root, ec);
}

TEST(RosbagWorker, StatusReportsIdleWithoutHoldingLockForDirectoryScan) {
  const auto tmp_root =
      std::filesystem::temp_directory_path() / "meister_rosbag_status_idle_test";
  std::error_code ec;
  std::filesystem::remove_all(tmp_root, ec);
  RosbagWorker worker(tmp_root);
  const json st = worker.Status();
  EXPECT_TRUE(st.at("available").get<bool>());
  EXPECT_FALSE(st.at("recording").get<bool>());
  EXPECT_DOUBLE_EQ(st.at("elapsed_sec").get<double>(), 0.0);
  EXPECT_EQ(st.at("size_bytes").get<std::uint64_t>(), 0u);
}

}  // namespace
}  // namespace umeonigiri_webnav
