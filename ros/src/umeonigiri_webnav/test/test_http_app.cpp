// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "stub_param_source.hpp"
#include "umeonigiri_webnav/http_app.hpp"
#include "umeonigiri_webnav/http_support.hpp"
#include "umeonigiri_webnav/map_cache.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {
namespace {

using json = nlohmann::json;
using Grid = nav_msgs::msg::OccupancyGrid;

constexpr const char* kStrongTag = "\"923a0a5ea697ccb5\"";

bool HasPngMagic(const std::string& body) {
  return body.size() >= 4 && body.compare(0, 4, "\x89PNG", 4) == 0;
}

Grid::ConstSharedPtr MakeGrid(int size = 32, int wall_row = 10) {
  auto grid = std::make_shared<Grid>();
  grid->info.width = static_cast<uint32_t>(size);
  grid->info.height = static_cast<uint32_t>(size);
  grid->info.resolution = 0.05;
  grid->info.origin.position.x = -1.0;
  grid->info.origin.position.y = -2.0;
  grid->data.assign(static_cast<std::size_t>(size) * size, 0);
  if (wall_row >= 0) {
    for (int c = 0; c < size; ++c) {
      grid->data[static_cast<std::size_t>(wall_row) * size + c] = 100;
    }
  }
  return grid;
}

std::vector<std::string> KeysOf(const json& object) {
  std::vector<std::string> keys;
  for (auto it = object.begin(); it != object.end(); ++it) {
    keys.push_back(it.key());
  }
  std::sort(keys.begin(), keys.end());
  return keys;
}

// Holds response by value; status == 0 indicates connection failure.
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

class StubMapSource : public MapSource {
 public:
  void SetGrid(Grid::ConstSharedPtr grid) { cache_.SetGrid(std::move(grid)); }
  MapCache::Stats stats() const { return cache_.stats(); }

  std::optional<json> Metadata() override {
    const MapSnapshot snapshot = cache_.Snapshot();
    if (!snapshot.grid) {
      return std::nullopt;
    }
    return MetadataOf(*snapshot.grid, snapshot.bounds);
  }
  std::optional<MapImage> RenderPng() override { return cache_.RenderPng(); }
  std::optional<json> RobotPose() override { return std::nullopt; }
  std::vector<Waypoint> CoverageWaypoints(double, double) override {
    return coverage_waypoints;
  }

  std::vector<Waypoint> coverage_waypoints;

 private:
  MapCache cache_;
};

class StubNavSink : public NavSink {
 public:
  json Status() const override { return json{{"state", "idle"}, {"message", "stub"}}; }
  void Submit(const std::vector<Waypoint>& waypoints) override { submitted = waypoints; }
  void Cancel() override { canceled = true; }

  std::vector<Waypoint> submitted;
  bool canceled = false;
};

class StubVisionSource : public VisionSource {
 public:
  json Status() override { return json{{"monitor", true}, {"has_frame", false}}; }
  std::optional<VisionFrame> Latest(long, double) override { return std::nullopt; }
  void SetEnabled(bool) override {}
};

class StubModeSink : public ModeSink {
 public:
  std::string Mode() override { return mode; }
  std::string SwitchToLocalization() override {
    if (!switch_error.empty()) {
      return switch_error;
    }
    mode = "localization";
    switch_called = true;
    return {};
  }
  std::string SwitchToMapping() override {
    if (!switch_error.empty()) {
      return switch_error;
    }
    mode = "mapping";
    mapping_called = true;
    return {};
  }
  std::vector<std::string> ListMaps() override { return maps; }
  std::string SaveMap(const std::string& name) override {
    saved_name = name;
    return save_error;
  }
  std::string DeleteMap(const std::string& name) override {
    deleted_name = name;
    return delete_error;
  }
  void SetInitialPose(double x, double y, double yaw) override {
    pose = {x, y, yaw};
  }

  std::string mode{"mapping"};
  std::vector<std::string> maps{"warehouse", "lab"};
  std::string switch_error;
  std::string save_error;
  std::string delete_error;
  std::string saved_name;
  std::string deleted_name;
  bool switch_called{false};
  bool mapping_called{false};
  std::array<double, 3> pose{0.0, 0.0, 0.0};
};

class HttpServer {
 public:
  HttpServer() {
    RegisterRoutes(server_, std::filesystem::path(UMEONIGIRI_WEBUI_DIR), source_, sink_,
                   vision_, mode_, params_);
    port_ = server_.bind_to_any_port("127.0.0.1");
    thread_ = std::thread([this] { server_.listen_after_bind(); });
    server_.wait_until_ready();
    client_ = std::make_unique<httplib::Client>("127.0.0.1", port_);
  }
  ~HttpServer() {
    server_.stop();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  HttpServer(const HttpServer&) = delete;
  HttpServer& operator=(const HttpServer&) = delete;

  StubMapSource& source() { return source_; }
  StubNavSink& sink() { return sink_; }
  StubModeSink& mode() { return mode_; }
  Reply Delete(const std::string& path) { return ToReply(client_->Delete(path)); }

  Reply Get(const std::string& path) { return ToReply(client_->Get(path)); }
  Reply Get(const std::string& path, const httplib::Headers& headers) {
    return ToReply(client_->Get(path, headers));
  }
  Reply GetWithTag(const std::string& path, const std::string& tag) {
    return Get(path, httplib::Headers{{"If-None-Match", tag}});
  }
  Reply Post(const std::string& path, const std::string& body) {
    return ToReply(client_->Post(path, body, "application/json"));
  }

 private:
  httplib::Server server_;
  StubMapSource source_;
  StubNavSink sink_;
  StubVisionSource vision_;
  StubModeSink mode_;
  test::StubParamSource params_;
  int port_ = 0;
  std::thread thread_;
  std::unique_ptr<httplib::Client> client_;
};

TEST(HttpAppConditionalGet, UnchangedMapYields304) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());

  const Reply first = server.Get("/api/map.png");
  ASSERT_EQ(first.status, 200);
  const std::string etag = first.Header("ETag");
  ASSERT_FALSE(etag.empty());
  EXPECT_TRUE(HasPngMagic(first.body));
  EXPECT_EQ(first.Header("Cache-Control"), "no-cache");

  const Reply second = server.GetWithTag("/api/map.png", etag);
  EXPECT_EQ(second.status, 304);
  EXPECT_TRUE(second.body.empty());
  EXPECT_EQ(second.Header("ETag"), etag);
}

TEST(HttpAppConditionalGet, EmittedTagIsRfcQuoted) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());

  const Reply response = server.Get("/api/map.png");
  const std::string etag = response.Header("ETag");
  ASSERT_GE(etag.size(), 2u);
  EXPECT_EQ(etag.front(), '"');
  EXPECT_EQ(etag.back(), '"');
  EXPECT_FALSE(etag.substr(1, etag.size() - 2).empty());
  EXPECT_EQ(etag.find(' '), std::string::npos);
}

TEST(HttpAppConditionalGet, RfcFormsAllMatch) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());
  const Reply first = server.Get("/api/map.png");
  const std::string etag = first.Header("ETag");
  ASSERT_FALSE(etag.empty());
  const std::string raw = etag.substr(1, etag.size() - 2);

  EXPECT_EQ(server.GetWithTag("/api/map.png", etag).status, 304);
  EXPECT_EQ(server.GetWithTag("/api/map.png", "W/" + etag).status, 304);
  EXPECT_EQ(server.GetWithTag("/api/map.png", "  W/" + etag + "  ").status, 304);
  EXPECT_EQ(server.GetWithTag("/api/map.png", "\"other\", " + etag).status, 304);
  EXPECT_EQ(server.GetWithTag("/api/map.png", "\"other\", W/\"x\", " + etag).status, 304);
  EXPECT_EQ(server.GetWithTag("/api/map.png", "*").status, 304);
  EXPECT_EQ(server.GetWithTag("/api/map.png", raw).status, 304);
  EXPECT_EQ(server.Get("/api/map.png", httplib::Headers{{"If-None-Match", "\"other\""},
                                                        {"If-None-Match", etag}})
                .status,
            304);
}

TEST(HttpAppConditionalGet, StaleTagYieldsFullBody) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());

  for (const std::string stale :
       {"\"deadbeefdeadbeef\"", "deadbeefdeadbeef", "W/\"deadbeefdeadbeef\"", "\"0\""}) {
    const Reply response = server.GetWithTag("/api/map.png", stale);
    EXPECT_EQ(response.status, 200) << stale;
    EXPECT_TRUE(HasPngMagic(response.body)) << stale;
    EXPECT_EQ(response.Header("Content-Type"), "image/png") << stale;
  }
}

TEST(HttpAppConditionalGet, ChangedMapYieldsNewBytes) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());
  const Reply first = server.Get("/api/map.png");
  ASSERT_EQ(first.status, 200);

  server.source().SetGrid(MakeGrid(32, 20));
  const Reply second = server.GetWithTag("/api/map.png", first.Header("ETag"));
  EXPECT_EQ(second.status, 200);
  EXPECT_NE(second.Header("ETag"), first.Header("ETag"));
  EXPECT_NE(second.body, first.body);
  EXPECT_TRUE(HasPngMagic(second.body));
}

TEST(HttpAppConditionalGet, NotModifiedDoesNotRecomputePng) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());

  const Reply first = server.Get("/api/map.png");
  ASSERT_EQ(first.status, 200);
  EXPECT_EQ(server.source().stats().crop_calls, 1u);
  EXPECT_EQ(server.source().stats().encode_calls, 1u);

  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(server.GetWithTag("/api/map.png", first.Header("ETag")).status, 304);
  }
  EXPECT_EQ(server.source().stats().crop_calls, 1u);
  EXPECT_EQ(server.source().stats().encode_calls, 1u);

  server.source().SetGrid(MakeGrid(32, 20));
  EXPECT_EQ(server.GetWithTag("/api/map.png", first.Header("ETag")).status, 200);
  EXPECT_EQ(server.source().stats().crop_calls, 2u);
  EXPECT_EQ(server.source().stats().encode_calls, 2u);
}

TEST(HttpAppConditionalGet, RepeatPollsStayNotModified) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());
  const std::string etag = server.Get("/api/map.png").Header("ETag");
  ASSERT_FALSE(etag.empty());
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(server.GetWithTag("/api/map.png", etag).status, 304);
  }
}

TEST(HttpAppConditionalGet, NoStoreIsGone) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());
  EXPECT_NE(server.Get("/api/map.png").Header("Cache-Control"), "no-store");
}

TEST(HttpAppConditionalGet, QueryStringStillRoutes) {
  HttpServer server;
  server.source().SetGrid(MakeGrid());
  const Reply first = server.Get("/api/map.png?t=12345");
  ASSERT_EQ(first.status, 200);
  EXPECT_EQ(server.GetWithTag("/api/map.png?t=99999", first.Header("ETag")).status, 304);
}

TEST(HttpAppConditionalGet, NoMapIs404) {
  HttpServer server;
  EXPECT_EQ(server.Get("/api/map.png").status, 404);
}

TEST(HttpAppMapJson, MetadataKeys) {
  HttpServer server;
  server.source().SetGrid(MakeGrid(20));

  const Reply response = server.Get("/api/map");
  ASSERT_EQ(response.status, 200);
  EXPECT_EQ(response.Header("Content-Type"), "application/json");

  const json payload = json::parse(response.body);
  EXPECT_TRUE(payload.at("has_map").get<bool>());
  EXPECT_EQ(payload.at("image_url"), "/api/map.png");
  EXPECT_EQ(KeysOf(payload), (std::vector<std::string>{"has_map", "height", "image_url",
                                                       "origin", "resolution", "width"}));
  EXPECT_EQ(KeysOf(payload.at("origin")), (std::vector<std::string>{"x", "y"}));
}

TEST(HttpAppMapJson, NoMapShape) {
  HttpServer server;
  const Reply response = server.Get("/api/map");
  ASSERT_EQ(response.status, 200);
  EXPECT_EQ(json::parse(response.body), (json{{"has_map", false}}));
}

TEST(EtagMatchesUnit, StrongMatches) {
  EXPECT_TRUE(EtagMatches(std::string(kStrongTag), kStrongTag));
}

TEST(EtagMatchesUnit, StaleDoesNotMatch) {
  EXPECT_FALSE(EtagMatches(std::string("\"deadbeefdeadbeef\""), kStrongTag));
  EXPECT_FALSE(EtagMatches(std::string("923a0a5ea697ccb"), kStrongTag));
  EXPECT_FALSE(EtagMatches(std::string("\"923a0a5ea697ccb5x\""), kStrongTag));
  EXPECT_FALSE(EtagMatches(std::string("x923a0a5ea697ccb5"), kStrongTag));
}

TEST(EtagMatchesUnit, WeakMatchesStrong) {
  EXPECT_TRUE(EtagMatches(std::string("W/") + kStrongTag, kStrongTag));
  EXPECT_TRUE(EtagMatches(std::string("w/") + kStrongTag, kStrongTag));
  EXPECT_TRUE(EtagMatches(std::string("  W/  ") + kStrongTag + "  ", kStrongTag));
}

TEST(EtagMatchesUnit, StarMatches) {
  EXPECT_TRUE(EtagMatches(std::string("*"), kStrongTag));
}

TEST(EtagMatchesUnit, ListWithWhitespace) {
  EXPECT_TRUE(
      EtagMatches(std::string("\"aaaaaaaaaaaaaaa\", W/") + kStrongTag, kStrongTag));
  EXPECT_TRUE(EtagMatches(std::string("W/") + kStrongTag + ",\"a\",\"b\"", kStrongTag));
}

TEST(EtagMatchesUnit, LegacyUnquotedForm) {
  // Unquoted legacy ETag format.
  const std::string raw = "923a0a5ea697ccb5";
  EXPECT_TRUE(EtagMatches(raw, kStrongTag));
  EXPECT_TRUE(EtagMatches("W/" + raw, kStrongTag));
  EXPECT_TRUE(EtagMatches("\"other\", " + raw, kStrongTag));
}

TEST(EtagMatchesUnit, AbsentHeader) {
  EXPECT_FALSE(EtagMatches(std::nullopt, kStrongTag));
  EXPECT_FALSE(EtagMatches(std::string(""), kStrongTag));
}

TEST(EtagMatchesUnit, UnparsableElements) {
  EXPECT_FALSE(EtagMatches(std::string("\"\""), kStrongTag));
  EXPECT_FALSE(EtagMatches(std::string("W/"), kStrongTag));
  EXPECT_FALSE(EtagMatches(std::string(",,"), kStrongTag));
  EXPECT_FALSE(EtagMatches(std::string("\"unclosed"), kStrongTag));
}

TEST(EtagMatchesUnit, EntityTagIsQuoted) {
  EXPECT_EQ(EntityTag("deadbeef"), "\"deadbeef\"");
  EXPECT_NE(EntityTag("deadbeef"), "deadbeef");
}

TEST(HttpAppNavApi, StatusIsPassedThrough) {
  HttpServer server;
  const Reply response = server.Get("/api/status");
  ASSERT_EQ(response.status, 200);
  EXPECT_EQ(json::parse(response.body).at("state"), "idle");
}

TEST(HttpAppNavApi, SubmitValidWaypoints) {
  HttpServer server;
  const Reply response = server.Post(
      "/api/nav", R"({"waypoints":[{"x":1.5,"y":-2,"yaw":0.5},{"x":"3","y":4}]})");
  ASSERT_EQ(response.status, 200);
  const json payload = json::parse(response.body);
  EXPECT_EQ(payload.at("status"), "submitted");
  EXPECT_EQ(payload.at("count"), 2);

  ASSERT_EQ(server.sink().submitted.size(), 2u);
  EXPECT_DOUBLE_EQ(server.sink().submitted[0].x, 1.5);
  EXPECT_DOUBLE_EQ(server.sink().submitted[0].y, -2.0);
  EXPECT_DOUBLE_EQ(server.sink().submitted[0].yaw, 0.5);
  EXPECT_DOUBLE_EQ(server.sink().submitted[1].x, 3.0);
  EXPECT_DOUBLE_EQ(server.sink().submitted[1].y, 4.0);
  EXPECT_DOUBLE_EQ(server.sink().submitted[1].yaw, 0.0);
}

TEST(HttpAppNavApi, RejectsBadBodies) {
  HttpServer server;
  for (const std::string body : {"", "not json", "{}", R"({"waypoints":[]})",
                                 R"({"waypoints":[{"y":1}]})",
                                 R"({"waypoints":[{"x":"a","y":1}]})"}) {
    const Reply response = server.Post("/api/nav", body);
    EXPECT_EQ(response.status, 400) << body;
    EXPECT_FALSE(json::parse(response.body).at("error").get<std::string>().empty())
        << body;
  }
  EXPECT_TRUE(server.sink().submitted.empty());
}

TEST(HttpAppNavApi, CancelRequestsCancellation) {
  HttpServer server;
  const Reply response = server.Post("/api/cancel", "");
  ASSERT_EQ(response.status, 200);
  EXPECT_EQ(json::parse(response.body), (json{{"status", "cancel_requested"}}));
  EXPECT_TRUE(server.sink().canceled);
}

TEST(HttpAppNavApi, RejectsNonFiniteWaypoints) {
  HttpServer server;
  for (const std::string body : {R"({"waypoints":[{"x":"nan","y":0}]})",
                                 R"({"waypoints":[{"x":"inf","y":0}]})",
                                 R"({"waypoints":[{"x":"-inf","y":0}]})",
                                 R"({"waypoints":[{"x":"NaN","y":0}]})",
                                 R"({"waypoints":[{"x":0,"y":"infinity"}]})",
                                 R"({"waypoints":[{"x":0,"y":0,"yaw":"nan"}]})"}) {
    const Reply response = server.Post("/api/nav", body);
    EXPECT_EQ(response.status, 400) << body;
    EXPECT_FALSE(json::parse(response.body).at("error").get<std::string>().empty())
        << body;
  }
  EXPECT_TRUE(server.sink().submitted.empty());
}

TEST(HttpAppNavApi, RejectsPartiallyNumericStrings) {
  HttpServer server;
  for (const std::string body : {R"({"waypoints":[{"x":"1.5abc","y":0}]})",
                                 R"({"waypoints":[{"x":"1.5.2","y":0}]})",
                                 R"({"waypoints":[{"x":"0x10","y":0}]})"}) {
    const Reply response = server.Post("/api/nav", body);
    EXPECT_EQ(response.status, 400) << body;
  }
  EXPECT_TRUE(server.sink().submitted.empty());
}

TEST(HttpAppNavApi, KeepsAcceptingNumericStrings) {
  HttpServer server;
  const Reply response = server.Post(
      "/api/nav", R"({"waypoints":[{"x":"1.5","y":"-2","yaw":"0.5"}]})");
  ASSERT_EQ(response.status, 200);
  ASSERT_EQ(server.sink().submitted.size(), 1u);
  EXPECT_DOUBLE_EQ(server.sink().submitted[0].x, 1.5);
  EXPECT_DOUBLE_EQ(server.sink().submitted[0].y, -2.0);
  EXPECT_DOUBLE_EQ(server.sink().submitted[0].yaw, 0.5);
}

TEST(HttpAppInitialPoseApi, RejectsNonFinitePose) {
  HttpServer server;
  for (const std::string body : {R"({"x":"nan","y":0})", R"({"x":0,"y":"inf"})",
                                 R"({"x":0,"y":0,"yaw":"nan"})"}) {
    const Reply response = server.Post("/api/initialpose", body);
    EXPECT_EQ(response.status, 400) << body;
  }
  EXPECT_EQ(server.mode().pose, (std::array<double, 3>{0.0, 0.0, 0.0}));
}

TEST(HttpAppStaticFiles, ServesExplicitAssetsAndRejectsTraversal) {
  HttpServer server;
  const Reply index = server.Get("/");
  ASSERT_EQ(index.status, 200);
  EXPECT_EQ(index.Header("Content-Type"), "text/html; charset=utf-8");
  EXPECT_NE(index.body.find("html"), std::string::npos);

  EXPECT_EQ(server.Get("/app.js").status, 200);
  EXPECT_EQ(server.Get("/style.css").status, 200);
  EXPECT_EQ(server.Get("/nope.js").status, 404);
  EXPECT_EQ(server.Get("/../AGENTS.md").status, 404);
}

// Verifies --symlink-install symlinks under webui_dir remain servable.
TEST(HttpAppStaticFiles, FollowsSymlinkedAssetsUnderTheWebuiRoot) {
  namespace fs = std::filesystem;
  const fs::path sandbox =
      fs::temp_directory_path() /
      ("umeonigiri_webnav_" +
       std::string(testing::UnitTest::GetInstance()->current_test_info()->name()));
  fs::remove_all(sandbox);
  const fs::path root = sandbox / "share" / "webui";
  const fs::path source = sandbox / "src" / "webui";
  fs::create_directories(root / "js");
  fs::create_directories(source);
  {
    std::ofstream out(source / "app.js");
    out << "export const x = 1;\n";
  }
  std::error_code error;
  fs::create_symlink(source / "app.js", root / "js" / "app.js", error);
  ASSERT_FALSE(error) << error.message();

  StaticFiles files(root);
  httplib::Response served;
  served.status = 200;
  files.Serve(served, "/js/app.js", std::nullopt);
  EXPECT_EQ(served.status, 200);
  EXPECT_EQ(served.get_header_value("Content-Type"), "text/javascript; charset=utf-8");
  EXPECT_EQ(served.body, "export const x = 1;\n");

  httplib::Response escaped;
  escaped.status = 200;
  files.Serve(escaped, "/js/../../secret.txt", std::nullopt);
  EXPECT_EQ(escaped.status, 404);

  fs::remove_all(sandbox);
}

TEST(HttpModeRoutes, ReportsCurrentMode) {
  HttpServer server;
  const auto reply = server.Get("/api/mode");
  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(json::parse(reply.body)["mode"], "mapping");
}

TEST(HttpModeRoutes, SwitchingBackToMappingIsAccepted) {
  HttpServer server;
  const auto reply = server.Post("/api/mode", R"({"mode":"mapping"})");
  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(json::parse(reply.body)["mode"], "mapping");
  EXPECT_TRUE(server.mode().mapping_called);
  EXPECT_FALSE(server.mode().switch_called);
}

TEST(HttpModeRoutes, FailedSwitchBackIsReportedNotSwallowed) {
  HttpServer server;
  server.mode().switch_error = "自己位置推定側を止められませんでした";
  const auto reply = server.Post("/api/mode", R"({"mode":"mapping"})");
  EXPECT_EQ(reply.status, 409);
  EXPECT_EQ(json::parse(reply.body)["error"], "自己位置推定側を止められませんでした");
}

TEST(HttpModeRoutes, UnknownModeIsRejectedWith400) {
  HttpServer server;
  EXPECT_EQ(server.Post("/api/mode", R"({"mode":"sleep"})").status, 400);
}

TEST(HttpModeRoutes, FailedSwitchIsReportedNotSwallowed) {
  HttpServer server;
  server.mode().switch_error = "地図生成側を止められませんでした";
  const auto reply = server.Post("/api/mode", R"({"mode":"localization"})");
  EXPECT_EQ(reply.status, 409);
  EXPECT_EQ(json::parse(reply.body)["error"], "地図生成側を止められませんでした");
}

TEST(HttpModeRoutes, SuccessfulSwitchReturnsTheNewMode) {
  HttpServer server;
  const auto reply = server.Post("/api/mode", R"({"mode":"localization"})");
  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(json::parse(reply.body)["mode"], "localization");
}

TEST(HttpMapRoutes, ListsSavedMaps) {
  HttpServer server;
  const auto reply = server.Get("/api/maps");
  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(json::parse(reply.body)["maps"].size(), 2u);
}

TEST(HttpMapRoutes, RejectsTraversalInSaveName) {
  HttpServer server;
  EXPECT_EQ(server.Post("/api/map/save", R"({"name":"../etc/passwd"})").status, 400);
  EXPECT_TRUE(server.mode().saved_name.empty());
}

TEST(HttpMapRoutes, SavesWithAValidName) {
  HttpServer server;
  const auto reply = server.Post("/api/map/save", R"({"name":"warehouse_1"})");
  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(server.mode().saved_name, "warehouse_1");
}

TEST(HttpMapRoutes, ReportsSaveFailure) {
  HttpServer server;
  server.mode().save_error = "map_saver が応答しません";
  const auto reply = server.Post("/api/map/save", R"({"name":"warehouse_1"})");
  EXPECT_EQ(reply.status, 409);
  EXPECT_EQ(json::parse(reply.body)["error"], "map_saver が応答しません");
}

TEST(HttpMapRoutes, DeletesAMap) {
  HttpServer server;
  const auto reply = server.Delete("/api/maps/warehouse");
  ASSERT_EQ(reply.status, 200);
  EXPECT_EQ(server.mode().deleted_name, "warehouse");
}

TEST(HttpMapRoutes, RejectsTraversalInDelete) {
  HttpServer server;
  const auto reply = server.Delete("/api/maps/..%2Fetc");
  EXPECT_NE(reply.status, 200);
  EXPECT_TRUE(server.mode().deleted_name.empty());
}

TEST(HttpMapRoutes, RejectsInvalidCharactersInDeleteName) {
  HttpServer server;
  EXPECT_EQ(server.Delete("/api/maps/a.b").status, 400);
  EXPECT_TRUE(server.mode().deleted_name.empty());
}

TEST(HttpInitialPose, PublishesTheGivenPose) {
  HttpServer server;
  const auto reply = server.Post("/api/initialpose", R"({"x":1.0,"y":2.0,"yaw":0.5})");
  ASSERT_EQ(reply.status, 200);
  EXPECT_DOUBLE_EQ(server.mode().pose[0], 1.0);
  EXPECT_DOUBLE_EQ(server.mode().pose[1], 2.0);
  EXPECT_DOUBLE_EQ(server.mode().pose[2], 0.5);
}

TEST(HttpInitialPose, RequiresXAndY) {
  HttpServer server;
  EXPECT_EQ(server.Post("/api/initialpose", R"({"x":1.0})").status, 400);
}

TEST(HttpAppStaticFiles, RevalidatesWithEtag) {
  HttpServer server;
  const Reply first = server.Get("/app.js");
  ASSERT_EQ(first.status, 200);
  const std::string etag = first.Header("ETag");
  ASSERT_FALSE(etag.empty());
  EXPECT_EQ(first.Header("Cache-Control"), "no-cache");

  const Reply second =
      server.Get("/app.js", httplib::Headers{{"If-None-Match", etag}});
  EXPECT_EQ(second.status, 304);
  EXPECT_TRUE(second.body.empty());
}

TEST(HttpInitialPose, RejectsNonNumericWithoutFailing) {
  HttpServer server;
  for (const std::string body : {R"({"x":"abc","y":2})", R"({"x":1,"y":"abc"})",
                                 R"({"x":{"v":1},"y":2})", R"({"x":null,"y":2})"}) {
    const Reply reply = server.Post("/api/initialpose", body);
    EXPECT_EQ(reply.status, 400) << body;
    EXPECT_FALSE(json::parse(reply.body).at("error").get<std::string>().empty()) << body;
  }
  EXPECT_DOUBLE_EQ(server.mode().pose[0], 0.0);
  EXPECT_DOUBLE_EQ(server.mode().pose[1], 0.0);
}

TEST(HttpInitialPose, AcceptsNumericStringsLikeWaypoints) {
  HttpServer server;
  const Reply reply =
      server.Post("/api/initialpose", R"({"x":"1.5","y":2,"yaw":"0.5"})");
  ASSERT_EQ(reply.status, 200);
  EXPECT_DOUBLE_EQ(server.mode().pose[0], 1.5);
  EXPECT_DOUBLE_EQ(server.mode().pose[1], 2.0);
  EXPECT_DOUBLE_EQ(server.mode().pose[2], 0.5);
}

TEST(HttpNavStopFlag, ParsesStopAndDefaultsToTrue) {
  HttpServer server;
  const Reply reply = server.Post(
      "/api/nav",
      R"({"waypoints":[{"x":1,"y":2,"stop":false},{"x":3,"y":4},{"x":5,"y":6,"stop":true}]})");
  ASSERT_EQ(reply.status, 200);
  ASSERT_EQ(server.sink().submitted.size(), 3u);
  EXPECT_FALSE(server.sink().submitted[0].stop);
  EXPECT_TRUE(server.sink().submitted[1].stop);
  EXPECT_TRUE(server.sink().submitted[2].stop);
}

TEST(HttpNavStopFlag, RejectsNonBooleanStop) {
  HttpServer server;
  const Reply reply = server.Post(
      "/api/nav", R"({"waypoints":[{"x":1,"y":2,"stop":"no"}]})");
  EXPECT_EQ(reply.status, 400);
  EXPECT_TRUE(server.sink().submitted.empty());
}

TEST(HttpAppValidation, RejectsNonObjectJsonAndClampsCoverageResponse) {
  HttpServer server;
  server.source().coverage_waypoints = {{1.0, 2.0, 0.0, false}};

  EXPECT_EQ(server.Post("/api/map/save", "[]").status, 400);
  EXPECT_EQ(server.Post("/api/coverage", "[]").status, 400);
  EXPECT_EQ(server.Post("/api/coverage", R"({"submit":"true"})").status, 400);

  const Reply clamped = server.Post(
      "/api/coverage", R"({"spacing_m":99.0,"clearance_m":0.01,"submit":false})");
  ASSERT_EQ(clamped.status, 200);
  const json body = json::parse(clamped.body);
  EXPECT_DOUBLE_EQ(body.at("spacing_m").get<double>(), 2.0);
  EXPECT_DOUBLE_EQ(body.at("clearance_m").get<double>(), 0.10);
}

TEST(HttpAppStaticFiles, RejectsDirectoryPath) {
  StaticFiles files(std::filesystem::path(UMEONIGIRI_WEBUI_DIR));
  httplib::Response res;
  res.status = 200;
  files.Serve(res, "/js", std::nullopt);
  EXPECT_EQ(res.status, 404);
}

TEST(HttpAppValidation, RejectsOutOfRangeWaypointsNonObjectItemsAndExcessiveCount) {
  HttpServer server;
  EXPECT_EQ(server.Post("/api/nav", R"({"waypoints":[123]})").status, 400);
  EXPECT_EQ(server.Post("/api/nav", R"({"waypoints":[{"x":5000,"y":0}]})").status, 400);
  EXPECT_EQ(server.Post("/api/initialpose", R"({"x":2000,"y":0})").status, 400);

  json huge = json::array();
  for (int i = 0; i < 5001; ++i) {
    huge.push_back(json{{"x", 1.0}, {"y", 2.0}});
  }
  EXPECT_EQ(server.Post("/api/nav", json{{"waypoints", huge}}.dump()).status, 400);
  EXPECT_TRUE(server.sink().submitted.empty());
}

TEST(HttpSupportUnit, SendJsonReplacesInvalidUtf8AndSupportsMjsAndRootIsInside) {
  httplib::Response res;
  const std::string invalid_utf8 = std::string("bad-ÿþ-name");
  EXPECT_NO_THROW(SendJson(res, json{{"name", invalid_utf8}}, 200));
  EXPECT_EQ(res.status, 200);
  const json parsed = json::parse(res.body, nullptr, false);
  ASSERT_FALSE(parsed.is_discarded());
  EXPECT_TRUE(parsed.contains("name"));

  EXPECT_EQ(MimeTypeOf("module.mjs"), "text/javascript; charset=utf-8");
  EXPECT_TRUE(IsInside("/", "/index.html"));
  EXPECT_FALSE(IsInside("/", "/"));
}

TEST(HttpAppAuthCookie, SessionCookieAuthorizesVisionGetWhenTokenSet) {
  struct ScopedEnv {
    ScopedEnv(const char* k, const char* v) : key(k) {
      if (const char* prev = std::getenv(k); prev != nullptr) {
        had_prev = true;
        prev_val = prev;
      }
      ::setenv(k, v, 1);
    }
    ~ScopedEnv() {
      if (had_prev) {
        ::setenv(key, prev_val.c_str(), 1);
      } else {
        ::unsetenv(key);
      }
    }
    const char* key;
    bool had_prev = false;
    std::string prev_val;
  } env("MEISTER_WEBUI_TOKEN", "test-secret-token-42");

  HttpServer server;
  // Unauthenticated GET /api/* must be rejected with 401.
  EXPECT_EQ(server.Get("/api/mode").status, 401);
  // Bearer header succeeds.
  EXPECT_EQ(
      server.Get("/api/mode", httplib::Headers{{"Authorization", "Bearer test-secret-token-42"}})
          .status,
      200);
  // Matching HttpOnly session cookie succeeds (used by <img src="/api/vision.mjpg">).
  EXPECT_EQ(
      server.Get("/api/mode", httplib::Headers{{"Cookie", "other=1; meister_webui_session=test-secret-token-42"}})
          .status,
      200);
  // Wrong cookie value is rejected.
  EXPECT_EQ(
      server.Get("/api/mode", httplib::Headers{{"Cookie", "meister_webui_session=wrong"}}).status,
      401);
}

}  // namespace
}  // namespace umeonigiri_webnav
