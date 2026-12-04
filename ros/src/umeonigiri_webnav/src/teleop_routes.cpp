// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/teleop_routes.hpp"

#include <cmath>
#include <string>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

bool ExtractFiniteDouble(const json& obj, const char* key, double* out) {
  if (!obj.contains(key) || !obj[key].is_number()) {
    return false;
  }
  const double value = obj[key].get<double>();
  if (!std::isfinite(value)) {
    return false;
  }
  *out = value;
  return true;
}

bool IsValidSuspensionMode(const std::string& mode) {
  return mode == "sync" || mode == "differential" || mode == "independent";
}

}  // namespace

void RegisterTeleopRoutes(httplib::Server& server, TeleopSink* teleop_sink) {
  server.Get("/api/teleop/status",
             [teleop_sink](const httplib::Request&, httplib::Response& res) {
               if (teleop_sink == nullptr) {
                 SendJson(res, json{
                                   {"available", false},
                                   {"active", false},
                                   {"cmd", {{"vx", 0.0}, {"wz", 0.0}}},
                                   {"suspension",
                                    {{"mode", "sync"},
                                     {"has_feedback", false},
                                     {"target",
                                      {{"rocker_left", 0.0},
                                       {"rocker_right", 0.0},
                                       {"bogie_left", 0.0},
                                       {"bogie_right", 0.0}}},
                                     {"actual",
                                      {{"rocker_left", 0.0},
                                       {"rocker_right", 0.0},
                                       {"bogie_left", 0.0},
                                       {"bogie_right", 0.0}}}}},
                               });
                 return;
               }
               SendJson(res, teleop_sink->Status());
             });

  server.Post("/api/teleop/cmd",
              [teleop_sink](const httplib::Request& req, httplib::Response& res) {
                if (teleop_sink == nullptr) {
                  SendJson(res, json{{"error", "teleop unavailable"}}, 503);
                  return;
                }
                const json body = json::parse(req.body, nullptr, false);
                double vx = 0.0;
                double wz = 0.0;
                if (body.is_discarded() || !body.is_object() ||
                    !ExtractFiniteDouble(body, "vx", &vx) ||
                    !ExtractFiniteDouble(body, "wz", &wz)) {
                  SendJson(res, json{{"error", "finite numeric vx and wz are required"}}, 400);
                  return;
                }
                const std::string error = teleop_sink->SetVelocity(vx, wz);
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 409);
                  return;
                }
                SendJson(res, json{{"status", "ok"}, {"teleop", teleop_sink->Status()}});
              });

  server.Post("/api/teleop/stop",
              [teleop_sink](const httplib::Request&, httplib::Response& res) {
                if (teleop_sink == nullptr) {
                  SendJson(res, json{{"error", "teleop unavailable"}}, 503);
                  return;
                }
                teleop_sink->StopDrive();
                SendJson(res, json{{"status", "stopped"}, {"teleop", teleop_sink->Status()}});
              });

  server.Post("/api/teleop/suspension",
              [teleop_sink](const httplib::Request& req, httplib::Response& res) {
                if (teleop_sink == nullptr) {
                  SendJson(res, json{{"error", "teleop unavailable"}}, 503);
                  return;
                }
                const json body = json::parse(req.body, nullptr, false);
                double rocker_left = 0.0;
                double rocker_right = 0.0;
                double bogie_left = 0.0;
                double bogie_right = 0.0;
                if (body.is_discarded() || !body.is_object() ||
                    !ExtractFiniteDouble(body, "rocker_left", &rocker_left) ||
                    !ExtractFiniteDouble(body, "rocker_right", &rocker_right) ||
                    !ExtractFiniteDouble(body, "bogie_left", &bogie_left) ||
                    !ExtractFiniteDouble(body, "bogie_right", &bogie_right)) {
                  SendJson(res,
                           json{{"error",
                                 "finite numeric rocker_left, rocker_right, bogie_left, "
                                 "bogie_right are required"}},
                           400);
                  return;
                }
                std::string mode = "independent";
                if (body.contains("mode")) {
                  if (!body["mode"].is_string() ||
                      !IsValidSuspensionMode(body["mode"].get<std::string>())) {
                    SendJson(res,
                             json{{"error", "mode must be sync, differential, or independent"}},
                             400);
                    return;
                  }
                  mode = body["mode"].get<std::string>();
                }
                const std::string error = teleop_sink->SetSuspension(
                    rocker_left, rocker_right, bogie_left, bogie_right, mode);
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 409);
                  return;
                }
                SendJson(res, json{{"status", "ok"}, {"teleop", teleop_sink->Status()}});
              });

  server.Post("/api/teleop/suspension/reset",
              [teleop_sink](const httplib::Request&, httplib::Response& res) {
                if (teleop_sink == nullptr) {
                  SendJson(res, json{{"error", "teleop unavailable"}}, 503);
                  return;
                }
                teleop_sink->ResetSuspension();
                SendJson(res, json{{"status", "reset"}, {"teleop", teleop_sink->Status()}});
              });
}

}  // namespace umeonigiri_webnav
