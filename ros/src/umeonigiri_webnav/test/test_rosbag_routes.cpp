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
      "/local_costmap/costmap_raw",
      "/local_costmap/costmap_raw_updates",
      "/global_costmap/obstacle_layer_raw",
      "/global_costmap/static_layer_updates",
      "/slam_toolbox/graph_visualization",
      "/auto_grasp/markers",
      "/gz/arm/joint_states",
      "/gz/arm/detach/grasp_red_can",
      "/gz/world/poses",
      "/planning_scene",
      "/rviz_visual_tools",
      "/follow_path/_action/feedback",
      "/rosbag2_recorder/status",
  };
  for (const auto& topic : drop_both) {
    EXPECT_TRUE(std::regex_search(topic, sim_exclude)) << "sim kept bloat: " << topic;
    EXPECT_TRUE(std::regex_search(topic, real_exclude)) << "real kept bloat: " << topic;
  }

  // Sim keeps /clock; real hardware excludes /clock and any /gz/* topics.
  EXPECT_FALSE(std::regex_search(std::string("/clock"), sim_exclude));
  EXPECT_TRUE(std::regex_search(std::string("/clock"), real_exclude));
  EXPECT_TRUE(std::regex_search(std::string("/gz/model/grasp_red_can/pose"), real_exclude));
}

TEST(RosbagWorker, BuildRecordArgsOmitsHiddenTopicsFlag) {
  const auto args = RosbagWorker::BuildRecordArgs("/tmp/ROSBAG/meister_real_test", false);
  EXPECT_EQ(std::find(args.begin(), args.end(), "--include-hidden-topics"), args.end());
  EXPECT_EQ(std::find(args.begin(), args.end(), "-a"), args.end());
  EXPECT_NE(std::find(args.begin(), args.end(), "--all-topics"), args.end());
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

TEST(RosbagRoutes, ListAndStreamDownloadWithRangeResumeAndTarIntegrity) {
  const auto tmp_root =
      std::filesystem::temp_directory_path() / "meister_rosbag_download_test";
  std::error_code ec;
  std::filesystem::remove_all(tmp_root, ec);

  const auto bag_dir = tmp_root / "meister_real_20261219_230000";
  std::filesystem::create_directories(bag_dir);
  const std::string meta_payload = "rosbag2_bagfile_information:\n  version: 9\n";
  std::string mcap_payload(300000, '\0');
  for (std::size_t i = 0; i < mcap_payload.size(); ++i) {
    mcap_payload[i] = static_cast<char>((i * 31u + 17u) & 0xFFu);
  }
  {
    std::ofstream out(bag_dir / "metadata.yaml", std::ios::binary);
    out.write(meta_payload.data(), static_cast<std::streamsize>(meta_payload.size()));
  }
  {
    std::ofstream out(bag_dir / "meister_real_20261219_230000_0.mcap", std::ios::binary);
    out.write(mcap_payload.data(), static_cast<std::streamsize>(mcap_payload.size()));
  }

  RosbagWorker worker(tmp_root);
  TestServer srv(&worker);
  httplib::Client cli("127.0.0.1", srv.port);

  // List saved bags.
  auto list_res = cli.Get("/api/rosbag/list");
  ASSERT_TRUE(list_res);
  EXPECT_EQ(list_res->status, 200);
  const json listed = json::parse(list_res->body);
  ASSERT_TRUE(listed.at("available").get<bool>());
  ASSERT_EQ(listed.at("bags").size(), 1u);
  EXPECT_EQ(listed.at("bags")[0].at("name"), "meister_real_20261219_230000");
  EXPECT_EQ(listed.at("bags")[0].at("file_count"), 2u);
  EXPECT_EQ(listed.at("bags")[0].at("size_bytes").get<std::uint64_t>(),
            meta_payload.size() + mcap_payload.size());
  EXPECT_EQ(listed.at("bags")[0].at("download_url"),
            "/api/rosbag/download/meister_real_20261219_230000.tar");

  // HEAD reports exact Content-Length, Accept-Ranges, and attachment filename.
  auto head_res = cli.Head("/api/rosbag/download/meister_real_20261219_230000.tar");
  ASSERT_TRUE(head_res);
  EXPECT_EQ(head_res->status, 200);
  EXPECT_EQ(head_res->get_header_value("Accept-Ranges"), "bytes");
  EXPECT_NE(head_res->get_header_value("Content-Disposition")
                .find("meister_real_20261219_230000.tar"),
            std::string::npos);
  const std::size_t expected_len = std::stoull(head_res->get_header_value("Content-Length"));
  EXPECT_GT(expected_len, mcap_payload.size());
  EXPECT_EQ(expected_len % 512u, 0u);

  // Full GET streams exact Content-Length bytes.
  auto full_res = cli.Get("/api/rosbag/download/meister_real_20261219_230000.tar");
  ASSERT_TRUE(full_res);
  EXPECT_EQ(full_res->status, 200);
  ASSERT_EQ(full_res->body.size(), expected_len);

  // Two partial Range GETs (simulating mobile resume) reconstruct identical archive.
  httplib::Headers h1{{"Range", "bytes=0-4095"}};
  auto part1 = cli.Get("/api/rosbag/download/meister_real_20261219_230000.tar", h1);
  ASSERT_TRUE(part1);
  EXPECT_EQ(part1->status, 206);
  EXPECT_EQ(part1->body.size(), 4096u);
  EXPECT_EQ(part1->get_header_value("Content-Range"),
            "bytes 0-4095/" + std::to_string(expected_len));

  httplib::Headers h2{{"Range", "bytes=4096-"}};
  auto part2 = cli.Get("/api/rosbag/download/meister_real_20261219_230000.tar", h2);
  ASSERT_TRUE(part2);
  EXPECT_EQ(part2->status, 206);
  const std::string combined = part1->body + part2->body;
  EXPECT_EQ(combined.size(), full_res->body.size());
  EXPECT_TRUE(combined == full_res->body);

  // Out-of-bounds range returns 416.
  httplib::Headers bad_range{{"Range", "bytes=999999999-"}};
  auto r416 = cli.Get("/api/rosbag/download/meister_real_20261219_230000.tar", bad_range);
  ASSERT_TRUE(r416);
  EXPECT_EQ(r416->status, 416);

  // Traversal and missing bag are rejected.
  auto bad_name = cli.Get("/api/rosbag/download/..%2Fetc");
  ASSERT_TRUE(bad_name);
  EXPECT_TRUE(bad_name->status == 400 || bad_name->status == 404);
  auto missing = cli.Get("/api/rosbag/download/does_not_exist.tar");
  ASSERT_TRUE(missing);
  EXPECT_EQ(missing->status, 404);

  // Verify archive extracts cleanly with system `tar` and preserves exact bytes.
  const auto tar_file = tmp_root / "downloaded.tar";
  const auto extract_dir = tmp_root / "extracted";
  std::filesystem::create_directories(extract_dir);
  {
    std::ofstream out(tar_file, std::ios::binary);
    out.write(full_res->body.data(), static_cast<std::streamsize>(full_res->body.size()));
  }
  const std::string cmd =
      "tar -xf '" + tar_file.string() + "' -C '" + extract_dir.string() + "'";
  ASSERT_EQ(std::system(cmd.c_str()), 0);
  {
    std::ifstream in(extract_dir / "meister_real_20261219_230000" /
                         "meister_real_20261219_230000_0.mcap",
                     std::ios::binary);
    const std::string got((std::istreambuf_iterator<char>(in)),
                          std::istreambuf_iterator<char>());
    EXPECT_EQ(got.size(), mcap_payload.size());
    EXPECT_TRUE(got == mcap_payload);
  }
  {
    std::ifstream in(extract_dir / "meister_real_20261219_230000" / "metadata.yaml",
                     std::ios::binary);
    const std::string got((std::istreambuf_iterator<char>(in)),
                          std::istreambuf_iterator<char>());
    EXPECT_EQ(got, meta_payload);
  }

  std::filesystem::remove_all(tmp_root, ec);
}

}  // namespace
}  // namespace umeonigiri_webnav
