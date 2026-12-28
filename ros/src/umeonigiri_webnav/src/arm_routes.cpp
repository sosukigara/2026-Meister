// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/arm_routes.hpp"

#include <cmath>
#include <string>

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

  server.Post("/api/arm/stop_on_detect",
              [arm_sink](const httplib::Request& req, httplib::Response& res) {
                if (arm_sink == nullptr) {
                  SendJson(res, json{{"error", "arm control unavailable"}}, 503);
                  return;
                }
                const json body = json::parse(req.body, nullptr, false);
                if (body.is_discarded() || !body.contains("enabled") ||
                    !body["enabled"].is_boolean()) {
                  SendJson(res, json{{"error", "enabled (boolean) is required"}}, 400);
                  return;
                }
                const bool enabled = body["enabled"].get<bool>();
                const std::string error = arm_sink->SetStopOnDetect(enabled);
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 409);
                  return;
                }
                SendJson(res, json{{"status", "ok"},
                                   {"stop_on_detect", enabled},
                                   {"arm", arm_sink->Status()}});
              });

  server.Get("/api/arm/manual/status",
             [arm_sink](const httplib::Request&, httplib::Response& res) {
               if (arm_sink == nullptr) {
                 SendJson(res, json{
                                   {"available", false},
                                   {"gate_ok", false},
                                   {"geometry_verified", false},
                                   {"feedback_ok", false},
                                   {"telemetry_ok", false},
                                   {"estop", false},
                                   {"auto_busy", false},
                                   {"auto_state", ""},
                                   {"moving", false},
                                   {"last_error", "manual arm control unavailable"},
                                   {"joints_rad", json::array()},
                                   {"gripper_m", 0.0},
                                   {"tcp_m", json::array()},
                                   {"gate_age_s", -1.0},
                                   {"feedback_age_s", -1.0},
                                   {"telemetry_age_s", -1.0},
                                   {"geometry", json::object()},
                               });
                 return;
               }
               SendJson(res, arm_sink->ManualStatus());
             });

  server.Post("/api/arm/manual/apply",
              [arm_sink](const httplib::Request& req, httplib::Response& res) {
                if (arm_sink == nullptr) {
                  SendJson(res, json{{"error", "manual arm control unavailable"}}, 503);
                  return;
                }
                const json body = json::parse(req.body, nullptr, false);
                if (body.is_discarded() || !body.is_object()) {
                  SendJson(res, json{{"error", "invalid json"}}, 400);
                  return;
                }
                for (const char* key : {"x", "y", "z", "j4", "gripper", "speed"}) {
                  if (!body.contains(key) || !body[key].is_number() ||
                      !std::isfinite(body[key].get<double>())) {
                    SendJson(res,
                             json{{"error", std::string(key) + " (finite number) is required"}},
                             400);
                    return;
                  }
                }
                const double speed = body["speed"].get<double>();
                if (speed < 0.05 || speed > 1.0) {
                  SendJson(res, json{{"error", "speed must be in [0.05, 1.0]"}}, 400);
                  return;
                }
                const std::string error = arm_sink->ManualApply(body);
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 409);
                  return;
                }
                SendJson(res, json{{"status", "accepted"},
                                   {"manual", arm_sink->ManualStatus()}});
              });

  server.Post("/api/arm/manual/stop",
              [arm_sink](const httplib::Request&, httplib::Response& res) {
                if (arm_sink == nullptr) {
                  SendJson(res, json{{"error", "manual arm control unavailable"}}, 503);
                  return;
                }
                const std::string error = arm_sink->ManualStop();
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 409);
                  return;
                }
                SendJson(res, json{{"status", "stopped"},
                                   {"manual", arm_sink->ManualStatus()}});
              });
}

}  // namespace umeonigiri_webnav
