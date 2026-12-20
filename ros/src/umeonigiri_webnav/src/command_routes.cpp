// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/command_routes.hpp"

#include <string>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"

namespace umeonigiri_webnav {

using nlohmann::json;

void RegisterCommandRoutes(httplib::Server& server, CommandSink* command_sink,
                           TeleopSink* teleop_sink, GamepadSink* gamepad_sink) {
  server.Get("/api/command/status",
             [command_sink](const httplib::Request&, httplib::Response& res) {
               if (command_sink == nullptr) {
                 SendJson(res, json{
                                   {"state", "unavailable"},
                                   {"message", "コマンド実行機能は無効です"},
                                   {"raw_text", ""},
                                   {"intent", ""},
                                   {"nlu_tier", ""},
                                   {"step_index", 0},
                                   {"step_count", 0},
                                   {"current_action", ""},
                                   {"progress", 0.0},
                               });
                 return;
               }
               SendJson(res, command_sink->Status());
             });

  server.Post("/api/command",
              [command_sink, teleop_sink, gamepad_sink](const httplib::Request& req,
                                                        httplib::Response& res) {
                if (command_sink == nullptr) {
                  SendJson(res, json{{"error", "command execution unavailable"}}, 503);
                  return;
                }
                const json body = json::parse(req.body, nullptr, false);
                if (body.is_discarded() || !body.is_object()) {
                  SendJson(res, json{{"error", "invalid json object"}}, 400);
                  return;
                }
                if (body.value("needs_confirmation", false)) {
                  SendJson(res, json{{"error", "command requires user confirmation"}}, 400);
                  return;
                }
                if (!body.contains("command") && !body.contains("intent") && !body.contains("steps")) {
                  SendJson(res, json{{"error", "missing command payload"}}, 400);
                  return;
                }
                // Disarm gamepad and stop manual teleop only after payload validation succeeds
                // so malformed requests cannot interrupt active manual control.
                if (gamepad_sink != nullptr) {
                  gamepad_sink->SetEnabled(false);
                }
                if (teleop_sink != nullptr) {
                  teleop_sink->StopDrive();
                }
                const std::string error = command_sink->Execute(body);
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 400);
                  return;
                }
                SendJson(res, json{{"status", "accepted"}, {"command", command_sink->Status()}});
              });

  server.Post("/api/command/cancel",
              [command_sink](const httplib::Request&, httplib::Response& res) {
                if (command_sink == nullptr) {
                  SendJson(res, json{{"error", "command execution unavailable"}}, 503);
                  return;
                }
                command_sink->Cancel();
                SendJson(res, json{{"status", "cancel_requested"},
                                   {"command", command_sink->Status()}});
              });
}

}  // namespace umeonigiri_webnav
