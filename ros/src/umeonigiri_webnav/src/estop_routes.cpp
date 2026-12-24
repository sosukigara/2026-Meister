// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/estop_routes.hpp"

#include <string>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/http_support.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

}  // namespace

void RegisterEstopRoutes(httplib::Server& server, EstopSink* estop_sink) {
  server.Get("/api/estop", [estop_sink](const httplib::Request&, httplib::Response& res) {
    if (estop_sink == nullptr) {
      SendJson(res, json{{"available", false}, {"engaged", false}});
      return;
    }
    json status = estop_sink->Status();
    status["available"] = true;
    SendJson(res, status);
  });

  server.Post("/api/estop", [estop_sink](const httplib::Request& req, httplib::Response& res) {
    if (estop_sink == nullptr) {
      SendJson(res, json{{"error", "estop unavailable"}}, 503);
      return;
    }
    const json body = json::parse(req.body, nullptr, false);
    if (body.is_discarded() || !body.is_object() || !body.contains("engage") ||
        !body["engage"].is_boolean()) {
      SendJson(res, json{{"error", "boolean engage is required"}}, 400);
      return;
    }
    const bool engage = body["engage"].get<bool>();
    if (engage) {
      const std::string warning = estop_sink->Engage();
      json payload = {{"status", "engaged"}, {"estop", estop_sink->Status()}};
      if (!warning.empty()) {
        payload["warning"] = warning;
      }
      SendJson(res, payload);
      return;
    }
    // Release must not restart Sinks on its own; the operator re-arms FOC explicitly.
    const std::string error = estop_sink->Release();
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"status", "released"}, {"estop", estop_sink->Status()}});
  });

  server.Post("/api/foc/arm", [estop_sink](const httplib::Request&, httplib::Response& res) {
    if (estop_sink == nullptr) {
      SendJson(res, json{{"error", "estop unavailable"}}, 503);
      return;
    }
    const std::string error = estop_sink->FocArm();
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"status", "armed"}, {"estop", estop_sink->Status()}});
  });

  server.Post("/api/foc/stop", [estop_sink](const httplib::Request&, httplib::Response& res) {
    if (estop_sink == nullptr) {
      SendJson(res, json{{"error", "estop unavailable"}}, 503);
      return;
    }
    const std::string error = estop_sink->FocStop();
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"status", "stopped"}, {"estop", estop_sink->Status()}});
  });
}

}  // namespace umeonigiri_webnav
