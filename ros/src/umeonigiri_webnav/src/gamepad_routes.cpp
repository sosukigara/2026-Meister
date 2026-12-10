// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/gamepad_routes.hpp"

#include <algorithm>
#include <string>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"
#include "umeonigiri_webnav/teleop_worker.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

json UnavailableStatus() {
  return json{{"available", false}, {"connected", false}, {"enabled", false}};
}

}  // namespace

void RegisterGamepadRoutes(httplib::Server& server, GamepadSink* gamepad_sink) {
  server.Get("/api/teleop/gamepad",
             [gamepad_sink](const httplib::Request&, httplib::Response& res) {
               SendJson(res, gamepad_sink == nullptr ? UnavailableStatus()
                                                     : gamepad_sink->Status());
             });

  server.Post("/api/teleop/gamepad/enable",
              [gamepad_sink](const httplib::Request& req, httplib::Response& res) {
                if (gamepad_sink == nullptr) {
                  SendJson(res, json{{"error", "gamepad unavailable"}}, 503);
                  return;
                }
                const json body = json::parse(req.body, nullptr, false);
                if (body.is_discarded() || !body.is_object() || !body.contains("enabled") ||
                    !body["enabled"].is_boolean()) {
                  SendJson(res, json{{"error", "boolean enabled is required"}}, 400);
                  return;
                }
                const bool enabled = body["enabled"].get<bool>();
                if (!gamepad_sink->SetEnabled(enabled)) {
                  SendJson(res,
                           json{{"error", "controller is not connected"},
                                {"gamepad", gamepad_sink->Status()}},
                           409);
                  return;
                }
                SendJson(res,
                         json{{"status", enabled ? "armed" : "disarmed"},
                              {"enabled", enabled},
                              {"gamepad", gamepad_sink->Status()}});
              });

  server.Post("/api/teleop/gamepad/heartbeat",
              [gamepad_sink](const httplib::Request&, httplib::Response& res) {
                if (gamepad_sink == nullptr) {
                  SendJson(res, json{{"error", "gamepad unavailable"}}, 503);
                  return;
                }
                gamepad_sink->Heartbeat();
                SendJson(res, json{{"status", "ok"}});
              });

  server.Post("/api/teleop/gamepad/limits",
              [gamepad_sink](const httplib::Request& req, httplib::Response& res) {
                if (gamepad_sink == nullptr) {
                  SendJson(res, json{{"error", "gamepad unavailable"}}, 503);
                  return;
                }
                const json body = json::parse(req.body, nullptr, false);
                double max_vx = 0.0;
                double max_wz = 0.0;
                if (body.is_discarded() || !body.is_object() ||
                    !ExtractFiniteDouble(body, "max_vx", &max_vx) ||
                    !ExtractFiniteDouble(body, "max_wz", &max_wz) || max_vx <= 0.0 ||
                    max_wz <= 0.0) {
                  SendJson(res, json{{"error", "positive max_vx and max_wz are required"}},
                           400);
                  return;
                }
                max_vx = std::clamp(max_vx, 0.0, kTeleopMaxLinearMps);
                max_wz = std::clamp(max_wz, 0.0, kTeleopMaxAngularRadS);
                gamepad_sink->SetSpeedLimits(max_vx, max_wz);
                SendJson(res, json{{"status", "ok"},
                                   {"limits", {{"max_vx", max_vx}, {"max_wz", max_wz}}}});
              });
}

}  // namespace umeonigiri_webnav
