// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/arm_routes.hpp"

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"

namespace umeonigiri_webnav {

using nlohmann::json;

void RegisterArmRoutes(httplib::Server& server, ArmSink* arm_sink) {
  server.Get("/api/arm/status", [arm_sink](const httplib::Request&, httplib::Response& res) {
    if (arm_sink == nullptr) {
      SendJson(res, json{
                        {"available", false},
                        {"state", "OFFLINE"},
                        {"base_state", "OFFLINE"},
                        {"active_target", ""},
                        {"telemetry", json::object()},
                        {"last_grasp_result", json::object()},
                        {"updated_age_s", -1.0},
                    });
      return;
    }
    SendJson(res, arm_sink->Status());
  });

  server.Post("/api/arm/trigger", [arm_sink](const httplib::Request&, httplib::Response& res) {
    if (arm_sink == nullptr) {
      SendJson(res, json{{"error", "arm control unavailable"}}, 503);
      return;
    }
    const std::string error = arm_sink->Trigger();
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"status", "triggered"}, {"arm", arm_sink->Status()}});
  });

  server.Post("/api/arm/reset", [arm_sink](const httplib::Request&, httplib::Response& res) {
    if (arm_sink == nullptr) {
      SendJson(res, json{{"error", "arm control unavailable"}}, 503);
      return;
    }
    const std::string error = arm_sink->ResetSearch();
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"status", "reset"}, {"arm", arm_sink->Status()}});
  });
}

}  // namespace umeonigiri_webnav
