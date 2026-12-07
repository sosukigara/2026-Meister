// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/rosbag_routes.hpp"

#include <string>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"

namespace umeonigiri_webnav {

using nlohmann::json;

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
