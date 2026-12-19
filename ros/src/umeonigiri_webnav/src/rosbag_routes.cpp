// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/rosbag_routes.hpp"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"
#include "umeonigiri_webnav/rosbag_archive.hpp"
#include "umeonigiri_webnav/rosbag_worker.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

constexpr std::size_t kDownloadChunkBytes = 256ULL * 1024ULL;

std::string StripTarSuffix(std::string name) {
  if (name.size() > 4 && name.compare(name.size() - 4, 4, ".tar") == 0) {
    name.resize(name.size() - 4);
  }
  return name;
}

void HandleRosbagDownload(const httplib::Request& req, httplib::Response& res,
                          RosbagSink* rosbag_sink) {
  if (rosbag_sink == nullptr) {
    SendJson(res, json{{"error", "rosbag recorder unavailable"}}, 503);
    return;
  }
  const std::string bag_name = StripTarSuffix(req.matches[1].str());
  if (!RosbagWorker::IsValidBagName(bag_name)) {
    SendJson(res, json{{"error", "invalid rosbag name"}}, 400);
    return;
  }
  if (rosbag_sink->IsBagRecording(bag_name)) {
    SendJson(res, json{{"error", "rosbag is currently recording"}}, 409);
    return;
  }
  const auto bag_path = rosbag_sink->ResolveBagPath(bag_name);
  if (!bag_path) {
    SendJson(res, json{{"error", "rosbag not found"}}, 404);
    return;
  }
  auto archive_opt = RosbagTarArchive::Build(*bag_path, bag_name);
  if (!archive_opt) {
    SendJson(res, json{{"error", "rosbag archive is empty or unreadable"}}, 404);
    return;
  }
  auto archive = std::make_shared<RosbagTarArchive>(std::move(*archive_opt));
  const std::uint64_t total_size = archive->total_size();

  res.set_header("Content-Disposition",
                 "attachment; filename=\"" + bag_name + ".tar\"");
  res.set_header("Accept-Ranges", "bytes");
  res.set_header("ETag", EntityTag(archive->etag()));
  res.set_header("Cache-Control", "no-store");
  res.set_header("X-Content-Type-Options", "nosniff");
  res.set_header("X-Rosbag-Files", std::to_string(archive->file_count()));

  // Guard unsatisfiable byte ranges before installing the content provider
  // (cpp-httplib 0.14.3 drops connections if 416 is triggered on a provider).
  if (!req.ranges.empty()) {
    for (const auto& r : req.ranges) {
      const bool bad_start =
          r.first >= 0 && static_cast<std::uint64_t>(r.first) >= total_size;
      const bool bad_order = r.first >= 0 && r.second >= 0 && r.first > r.second;
      const bool bad_suffix = r.first < 0 && r.second <= 0;
      if (bad_start || bad_order || bad_suffix) {
        res.set_header("Content-Range", "bytes */" + std::to_string(total_size));
        res.status = 416;
        return;
      }
    }
  }

  // cpp-httplib natively parses Range headers, emits 206 + Content-Range,
  // and passes the resolved byte offset/length to this provider (and skips body on HEAD).
  auto reader = std::make_shared<RosbagTarReader>(archive);
  res.set_content_provider(
      static_cast<std::size_t>(total_size), "application/x-tar",
      [reader, total_size](std::size_t offset, std::size_t length,
                           httplib::DataSink& sink) -> bool {
        if (offset >= total_size) {
          return true;
        }
        const std::size_t remain = static_cast<std::size_t>(total_size - offset);
        const std::size_t want = std::min({length, remain, kDownloadChunkBytes});
        std::vector<char> buf(want);
        bool io_error = false;
        const std::size_t got = reader->ReadAt(offset, buf.data(), want, &io_error);
        if (io_error || got == 0) {
          return false;
        }
        return sink.write(buf.data(), got);
      });
}

}  // namespace

void RegisterRosbagRoutes(httplib::Server& server, RosbagSink* rosbag_sink) {
  server.Get("/api/rosbag/status", [rosbag_sink](const httplib::Request&, httplib::Response& res) {
    if (rosbag_sink == nullptr) {
      SendJson(res, json{
                        {"available", false},
                        {"recording", false},
                        {"bag_dir", ""},
                        {"active_bag", ""},
                        {"elapsed_sec", 0.0},
                        {"size_bytes", 0},
                        {"last_bag", ""},
                        {"last_error", ""},
                    });
      return;
    }
    SendJson(res, rosbag_sink->Status());
  });

  server.Get("/api/rosbag/list", [rosbag_sink](const httplib::Request&, httplib::Response& res) {
    if (rosbag_sink == nullptr) {
      SendJson(res, json{{"available", false}, {"bags", json::array()}});
      return;
    }
    SendJson(res, json{{"available", true}, {"bags", rosbag_sink->ListBags()}});
  });

  server.Get(R"(/api/rosbag/download/([^/]+))",
             [rosbag_sink](const httplib::Request& req, httplib::Response& res) {
               HandleRosbagDownload(req, res, rosbag_sink);
             });

  server.Post("/api/rosbag/start",
              [rosbag_sink](const httplib::Request& req, httplib::Response& res) {
                if (rosbag_sink == nullptr) {
                  SendJson(res, json{{"error", "rosbag recorder unavailable"}}, 503);
                  return;
                }
                std::string label;
                if (!req.body.empty()) {
                  const json body = json::parse(req.body, nullptr, false);
                  if (body.is_discarded() || !body.is_object()) {
                    SendJson(res, json{{"error", "invalid json"}}, 400);
                    return;
                  }
                  if (body.contains("name")) {
                    if (!body["name"].is_string()) {
                      SendJson(res, json{{"error", "name must be a string"}}, 400);
                      return;
                    }
                    label = body["name"].get<std::string>();
                  }
                }
                const std::string error = rosbag_sink->Start(label);
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 409);
                  return;
                }
                SendJson(res, json{{"status", "recording"}, {"rosbag", rosbag_sink->Status()}});
              });

  server.Post("/api/rosbag/stop", [rosbag_sink](const httplib::Request&, httplib::Response& res) {
    if (rosbag_sink == nullptr) {
      SendJson(res, json{{"error", "rosbag recorder unavailable"}}, 503);
      return;
    }
    const std::string error = rosbag_sink->Stop();
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"status", "stopped"}, {"rosbag", rosbag_sink->Status()}});
  });
}

}  // namespace umeonigiri_webnav
