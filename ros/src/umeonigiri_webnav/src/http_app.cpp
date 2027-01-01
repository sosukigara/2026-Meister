// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/http_app.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/arm_routes.hpp"
#include "umeonigiri_webnav/command_routes.hpp"
#include "umeonigiri_webnav/coverage_planner.hpp"
#include "umeonigiri_webnav/estop_routes.hpp"
#include "umeonigiri_webnav/gamepad_routes.hpp"
#include "umeonigiri_webnav/http_support.hpp"
#include "umeonigiri_webnav/map_store.hpp"
#include "umeonigiri_webnav/param_routes.hpp"
#include "umeonigiri_webnav/robot_model_routes.hpp"
#include "umeonigiri_webnav/rosbag_routes.hpp"
#include "umeonigiri_webnav/teleop_routes.hpp"
#include "umeonigiri_webnav/vision_routes.hpp"

namespace umeonigiri_webnav {
namespace {

using nlohmann::json;

constexpr std::size_t kMaxWaypoints = 5000;
constexpr double kMaxPoseCoordM = 1000.0;

// Accepts finite numbers and numeric strings (rejects NaN/Inf/partial parses).
double ToDouble(const json& value, const char* key) {
  const std::string not_a_number = std::string(key) + " must be a number";
  double result = 0.0;
  if (value.is_number()) {
    result = value.get<double>();
  } else if (value.is_string()) {
    const std::string text = value.get<std::string>();
    std::size_t consumed = 0;
    try {
      result = std::stod(text, &consumed);
    } catch (const std::exception&) {
      throw std::invalid_argument(not_a_number);
    }
    // Reject hex floats ("0x10") accepted by std::stod.
    if (consumed != text.size() ||
        text.find_first_of("xX") != std::string::npos) {
      throw std::invalid_argument(not_a_number);
    }
  } else {
    throw std::invalid_argument(not_a_number);
  }
  if (!std::isfinite(result)) {
    throw std::invalid_argument(std::string(key) + " must be finite");
  }
  return result;
}

std::string ParseWaypoints(const std::string& body, std::vector<Waypoint>& waypoints) {
  if (body.empty()) {
    return "invalid content length";
  }
  try {
    const json parsed = json::parse(body);
    if (!parsed.is_object()) {
      return "request body must be a json object";
    }
    const json& points = parsed.at("waypoints");
    if (!points.is_array() || points.empty()) {
      return "waypoints must be a non-empty list";
    }
    if (points.size() > kMaxWaypoints) {
      return "too many waypoints";
    }
    waypoints.reserve(points.size());
    for (const json& point : points) {
      if (!point.is_object()) {
        throw std::invalid_argument("each waypoint must be an object");
      }
      const double x = ToDouble(point.at("x"), "x");
      const double y = ToDouble(point.at("y"), "y");
      if (std::abs(x) > kMaxPoseCoordM || std::abs(y) > kMaxPoseCoordM) {
        throw std::invalid_argument("waypoint coordinates out of range");
      }
      const double yaw =
          point.contains("yaw") ? ToDouble(point.at("yaw"), "yaw") : 0.0;
      bool stop = true;
      if (point.contains("stop")) {
        if (!point.at("stop").is_boolean()) {
          throw std::invalid_argument("stop must be a boolean");
        }
        stop = point.at("stop").get<bool>();
      }
      waypoints.push_back(Waypoint{x, y, yaw, stop});
    }
  } catch (const std::exception& exc) {
    waypoints.clear();
    return exc.what();
  }
  return "";
}

}  // namespace

void ConfigureServer(httplib::Server& server) {
  server.set_payload_max_length(kMaxBodyBytes);
  // Avoids Nagle/delayed-ACK stalls and frequent keep-alive reconnects.
  server.set_tcp_nodelay(true);
  server.set_keep_alive_max_count(kKeepAliveMaxCount);
  server.set_keep_alive_timeout(kKeepAliveTimeoutSec);
  // Preserve caller-configured thread pool (e.g. MEISTER_WEBUI_THREADS) if already set.
  if (!server.new_task_queue) {
    server.new_task_queue = [] { return new httplib::ThreadPool(kThreadPoolSize); };
  }
  // Same-origin CSRF guard + optional Bearer token auth on state-changing requests.
  server.set_pre_routing_handler([](const httplib::Request& req, httplib::Response& res) {
    auto constant_time_equals = [](const std::string& a, const std::string& b) -> bool {
      const std::size_t max_len = std::max(a.size(), b.size());
      unsigned char diff = static_cast<unsigned char>(a.size() != b.size());
      for (std::size_t i = 0; i < max_len; ++i) {
        const unsigned char ca = i < a.size() ? static_cast<unsigned char>(a[i]) : 0;
        const unsigned char cb = i < b.size() ? static_cast<unsigned char>(b[i]) : 0;
        diff |= static_cast<unsigned char>(ca ^ cb);
      }
      return diff == 0;
    };
    auto extract_cookie = [](const std::string& cookie_header,
                             const std::string& name) -> std::string {
      std::size_t pos = 0;
      while (pos < cookie_header.size()) {
        while (pos < cookie_header.size() &&
               (cookie_header[pos] == ' ' || cookie_header[pos] == ';')) {
          ++pos;
        }
        const std::size_t semi = cookie_header.find(';', pos);
        const std::size_t end = (semi == std::string::npos) ? cookie_header.size() : semi;
        const std::size_t eq = cookie_header.find('=', pos);
        if (eq != std::string::npos && eq < end) {
          const std::string key = cookie_header.substr(pos, eq - pos);
          if (key == name) {
            return cookie_header.substr(eq + 1, end - (eq + 1));
          }
        }
        if (semi == std::string::npos) break;
        pos = semi + 1;
      }
      return "";
    };
    const char* tok = std::getenv("MEISTER_WEBUI_TOKEN");
    const bool has_token = (tok != nullptr && tok[0] != '\0');
    if (req.method == "GET" || req.method == "HEAD" || req.method == "OPTIONS") {
      // Protect /api/* GET and HEAD endpoints when MEISTER_WEBUI_TOKEN is configured while keeping static UI assets loadable.
      // Accept either Bearer header (fetch) or HttpOnly session cookie (<img src="/api/vision.mjpg">).
      if (has_token && (req.method == "GET" || req.method == "HEAD") &&
          req.path.rfind("/api/", 0) == 0) {
        const std::string expected_bearer = std::string("Bearer ") + tok;
        const std::string expected_cookie(tok);
        const bool bearer_ok =
            constant_time_equals(req.get_header_value("Authorization"), expected_bearer);
        const bool cookie_ok =
            req.has_header("Cookie") &&
            constant_time_equals(
                extract_cookie(req.get_header_value("Cookie"), "meister_webui_session"),
                expected_cookie);
        if (!bearer_ok && !cookie_ok) {
          SendJson(res, json{{"error", "unauthorized"}}, 401);
          return httplib::Server::HandlerResponse::Handled;
        }
      }
      return httplib::Server::HandlerResponse::Unhandled;
    }
    if (!req.body.empty()) {
      constexpr int kMaxJsonDepth = 32;
      int depth = 0;
      bool in_string = false;
      bool escaped = false;
      for (char ch : req.body) {
        if (in_string) {
          if (escaped) {
            escaped = false;
          } else if (ch == '\\') {
            escaped = true;
          } else if (ch == '"') {
            in_string = false;
          }
          continue;
        }
        if (ch == '"') {
          in_string = true;
        } else if (ch == '{' || ch == '[') {
          if (++depth > kMaxJsonDepth) {
            SendJson(res, json{{"error", "json nesting too deep"}}, 400);
            return httplib::Server::HandlerResponse::Handled;
          }
        } else if (ch == '}' || ch == ']') {
          if (depth > 0) --depth;
        }
      }
    }
    if (req.has_header("Sec-Fetch-Site")) {
      std::string sfs = req.get_header_value("Sec-Fetch-Site");
      std::transform(sfs.begin(), sfs.end(), sfs.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (sfs == "cross-site") {
        SendJson(res, json{{"error", "cross-site request blocked"}}, 403);
        return httplib::Server::HandlerResponse::Handled;
      }
    }
    if (req.has_header("Origin")) {
      // An Origin without a Host cannot be proven same-origin (HTTP/1.0 style request or
      // proxy stripping); fail closed rather than skipping the comparison.
      if (!req.has_header("Host")) {
        SendJson(res, json{{"error", "origin host missing"}}, 403);
        return httplib::Server::HandlerResponse::Handled;
      }
      const std::string origin = req.get_header_value("Origin");
      const std::string host = req.get_header_value("Host");
      const auto scheme_end = origin.find("://");
      std::string origin_host =
          (scheme_end != std::string::npos) ? origin.substr(scheme_end + 3) : origin;
      std::string normalized_host = host;
      std::transform(origin_host.begin(), origin_host.end(), origin_host.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      std::transform(normalized_host.begin(), normalized_host.end(), normalized_host.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (origin_host.empty() || origin_host != normalized_host) {
        SendJson(res, json{{"error", "origin mismatch"}}, 403);
        return httplib::Server::HandlerResponse::Handled;
      }
    }
    if (has_token) {
      const std::string expected = std::string("Bearer ") + tok;
      if (!constant_time_equals(req.get_header_value("Authorization"), expected)) {
        SendJson(res, json{{"error", "unauthorized"}}, 401);
        return httplib::Server::HandlerResponse::Handled;
      }
    }
    return httplib::Server::HandlerResponse::Unhandled;
  });
}

void RegisterRoutes(httplib::Server& server, const std::filesystem::path& webui_dir,
                    MapSource& map_source, NavSink& nav_sink,
                    VisionSource& vision_source, ModeSink& mode_sink,
                    ParamSource& param_source, ArmSink* arm_sink,
                    RosbagSink* rosbag_sink, CommandSink* command_sink,
                    TeleopSink* teleop_sink, GamepadSink* gamepad_sink,
                    EstopSink* estop_sink) {
  ConfigureServer(server);
  // Held by shared_ptr since webui_dir may be a temporary.
  const auto files = std::make_shared<StaticFiles>(webui_dir);

  server.Get("/", [files](const httplib::Request& req, httplib::Response& res) {
    files->Serve(res, "/index.html", JoinedIfNoneMatch(req));
  });
  // Exchanges a verified Bearer token (checked by pre-routing handler) for an HttpOnly
  // SameSite=Strict cookie so <img src="/api/vision.mjpg"> works when MEISTER_WEBUI_TOKEN is set.
  server.Post("/api/auth/session", [](const httplib::Request&, httplib::Response& res) {
    const char* tok = std::getenv("MEISTER_WEBUI_TOKEN");
    if (tok != nullptr && tok[0] != '\0') {
      res.set_header(
          "Set-Cookie",
          std::string("meister_webui_session=") + tok +
              "; Path=/api/; HttpOnly; SameSite=Strict");
    }
    SendJson(res, json{{"ok", true}});
  });
  server.Get("/index.html", [files](const httplib::Request& req, httplib::Response& res) {
    files->Serve(res, "/index.html", JoinedIfNoneMatch(req));
  });
  server.Get("/app.js", [files](const httplib::Request& req, httplib::Response& res) {
    files->Serve(res, "/app.js", JoinedIfNoneMatch(req));
  });
  server.Get("/style.css", [files](const httplib::Request& req, httplib::Response& res) {
    files->Serve(res, "/style.css", JoinedIfNoneMatch(req));
  });

  server.Get("/api/map", [&map_source](const httplib::Request&, httplib::Response& res) {
    std::optional<json> meta = map_source.Metadata();
    if (!meta) {
      SendJson(res, json{{"has_map", false}});
      return;
    }
    (*meta)["has_map"] = true;
    (*meta)["image_url"] = "/api/map.png";
    SendJson(res, *meta);
  });

  server.Get("/api/map.png",
             [&map_source](const httplib::Request& req, httplib::Response& res) {
               const std::optional<MapImage> image = map_source.RenderPng();
               if (!image) {
                 res.status = 404;
                 return;
               }
               const std::string etag = EntityTag(image->version);
               // no-cache forces ETag revalidation; no-store would bypass If-None-Match.
               res.set_header("ETag", etag);
               res.set_header("Cache-Control", "no-cache");
               if (EtagMatches(JoinedIfNoneMatch(req), etag)) {
                 res.status = 304;
                 return;
               }
               res.set_content(*image->bytes, "image/png");
             });

  server.Get("/api/pose",
             [&map_source](const httplib::Request&, httplib::Response& res) {
               std::optional<json> pose = map_source.RobotPose();
               json payload{{"has_pose", pose.has_value()}};
               if (pose) {
                 payload.update(*pose);
               }
               SendJson(res, payload);
             });

  server.Get("/api/status", [&nav_sink](const httplib::Request&, httplib::Response& res) {
    SendJson(res, nav_sink.Status());
  });

  server.Get("/api/mode", [&mode_sink](const httplib::Request&, httplib::Response& res) {
    SendJson(res, json{{"mode", mode_sink.Mode()}});
  });

  server.Post("/api/mode", [&mode_sink](const httplib::Request& req, httplib::Response& res) {
    const json body = json::parse(req.body, nullptr, false);
    if (body.is_discarded() || !body.is_object() || !body.contains("mode") ||
        !body["mode"].is_string()) {
      SendJson(res, json{{"error", "mode is required"}}, 400);
      return;
    }
    const std::string mode = body["mode"].get<std::string>();
    if (mode != "mapping" && mode != "localization") {
      SendJson(res, json{{"error", "unknown mode"}}, 400);
      return;
    }
    const std::string error =
        mode == "mapping" ? mode_sink.SwitchToMapping() : mode_sink.SwitchToLocalization();
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"mode", mode_sink.Mode()}});
  });

  server.Get("/api/maps", [&mode_sink](const httplib::Request&, httplib::Response& res) {
    SendJson(res, json{{"maps", mode_sink.ListMaps()}});
  });

  server.Post("/api/map/save", [&mode_sink](const httplib::Request& req, httplib::Response& res) {
    const json body = req.body.empty() ? json::object()
                                       : json::parse(req.body, nullptr, false);
    if (body.is_discarded() || !body.is_object()) {
      SendJson(res, json{{"error", "invalid json"}}, 400);
      return;
    }
    std::string name;
    if (body.contains("name")) {
      if (!body["name"].is_string()) {
        SendJson(res, json{{"error", "name must be a string"}}, 400);
        return;
      }
      name = body["name"].get<std::string>();
    }
    if (!name.empty() && !IsValidMapName(name)) {
      SendJson(res, json{{"error",
                          "name must be 1-64 chars of [A-Za-z0-9_-]"}}, 400);
      return;
    }
    const std::string error = mode_sink.SaveMap(name);
    if (!error.empty()) {
      SendJson(res, json{{"error", error}}, 409);
      return;
    }
    SendJson(res, json{{"status", "saved"}});
  });

  server.Delete(R"(/api/maps/([^/]+))",
                [&mode_sink](const httplib::Request& req, httplib::Response& res) {
                  const std::string name = req.matches[1];
                  if (!IsValidMapName(name)) {
                    SendJson(res, json{{"error", "invalid map name"}}, 400);
                    return;
                  }
                  const std::string error = mode_sink.DeleteMap(name);
                  if (!error.empty()) {
                    SendJson(res, json{{"error", error}}, 409);
                    return;
                  }
                  SendJson(res, json{{"status", "deleted"}});
                });

  server.Post("/api/initialpose",
              [&mode_sink](const httplib::Request& req, httplib::Response& res) {
                const json body = json::parse(req.body, nullptr, false);
                if (body.is_discarded() || !body.is_object() || !body.contains("x") ||
                    !body.contains("y")) {
                  SendJson(res, json{{"error", "x and y are required"}}, 400);
                  return;
                }
                double x = 0.0;
                double y = 0.0;
                double yaw = 0.0;
                try {
                  x = ToDouble(body.at("x"), "x");
                  y = ToDouble(body.at("y"), "y");
                  yaw = body.contains("yaw") ? ToDouble(body.at("yaw"), "yaw") : 0.0;
                } catch (const std::exception& exc) {
                  SendJson(res, json{{"error", exc.what()}}, 400);
                  return;
                }
                if (std::abs(x) > kMaxPoseCoordM || std::abs(y) > kMaxPoseCoordM) {
                  SendJson(res, json{{"error", "initial pose coordinates out of range"}}, 400);
                  return;
                }
                mode_sink.SetInitialPose(x, y, yaw);
                SendJson(res, json{{"status", "ok"}});
              });

  RegisterVisionRoutes(server, vision_source);
  RegisterParamRoutes(server, param_source);
  RegisterArmRoutes(server, arm_sink);
  RegisterRosbagRoutes(server, rosbag_sink);
  RegisterCommandRoutes(server, command_sink, teleop_sink, gamepad_sink);
  RegisterTeleopRoutes(server, teleop_sink);
  RegisterGamepadRoutes(server, gamepad_sink);
  RegisterEstopRoutes(server, estop_sink);
  RegisterRobotModelRoutes(server);

  // Catch-all static route must be registered last.
  server.Get(R"(/.*)", [files](const httplib::Request& req, httplib::Response& res) {
    files->Serve(res, req.path, JoinedIfNoneMatch(req));
  });

  server.Post("/api/nav",
              [&nav_sink, command_sink, teleop_sink, gamepad_sink](const httplib::Request& req,
                                                                   httplib::Response& res) {
                std::vector<Waypoint> waypoints;
                const std::string error = ParseWaypoints(req.body, waypoints);
                if (!error.empty()) {
                  SendJson(res, json{{"error", error}}, 400);
                  return;
                }
                if (command_sink != nullptr) {
                  command_sink->Cancel();
                }
                if (gamepad_sink != nullptr) {
                  gamepad_sink->SetEnabled(false);
                }
                if (teleop_sink != nullptr) {
                  teleop_sink->StopDrive();
                }
                nav_sink.Submit(waypoints);
                SendJson(res, json{{"status", "submitted"},
                                   {"count", static_cast<int>(waypoints.size())}});
              });

  server.Post("/api/cancel",
              [&nav_sink, command_sink, teleop_sink, gamepad_sink](const httplib::Request&,
                                                                   httplib::Response& res) {
                nav_sink.Cancel();
                if (command_sink != nullptr) {
                  command_sink->Cancel();
                }
                if (gamepad_sink != nullptr) {
                  gamepad_sink->SetEnabled(false);
                }
                if (teleop_sink != nullptr) {
                  teleop_sink->StopDrive();
                }
                SendJson(res, json{{"status", "cancel_requested"}});
              });

  server.Post("/api/coverage",
              [&map_source, &nav_sink, command_sink, teleop_sink, gamepad_sink](
                  const httplib::Request& req, httplib::Response& res) {
                double spacing_m = 0.48;
                double clearance_m = 0.30;
                bool submit = false;
                if (!req.body.empty()) {
                  const json body = json::parse(req.body, nullptr, false);
                  if (body.is_discarded() || !body.is_object()) {
                    SendJson(res, json{{"error", "invalid json"}}, 400);
                    return;
                  }
                  try {
                    if (body.contains("spacing_m")) {
                      spacing_m = ToDouble(body.at("spacing_m"), "spacing_m");
                    }
                    if (body.contains("clearance_m")) {
                      clearance_m = ToDouble(body.at("clearance_m"), "clearance_m");
                    }
                    if (body.contains("submit")) {
                      if (!body["submit"].is_boolean()) {
                        throw std::invalid_argument("submit must be a boolean");
                      }
                      submit = body["submit"].get<bool>();
                    }
                  } catch (const std::exception& exc) {
                    SendJson(res, json{{"error", exc.what()}}, 400);
                    return;
                  }
                }
                spacing_m = std::clamp(spacing_m, kMinCoverageSpacingM, kMaxCoverageSpacingM);
                clearance_m = std::clamp(clearance_m, kMinCoverageClearanceM, kMaxCoverageClearanceM);
                const std::vector<Waypoint> waypoints =
                    map_source.CoverageWaypoints(spacing_m, clearance_m);
                if (waypoints.empty()) {
                  SendJson(res,
                           json{{"error", "走行可能な床領域が地図上に見つかりません"}},
                           409);
                  return;
                }
                if (submit) {
                  if (command_sink != nullptr) {
                    command_sink->Cancel();
                  }
                  if (gamepad_sink != nullptr) {
                    gamepad_sink->SetEnabled(false);
                  }
                  if (teleop_sink != nullptr) {
                    teleop_sink->StopDrive();
                  }
                  nav_sink.Submit(waypoints);
                }
                json wp_json = json::array();
                double total_dist = 0.0;
                for (std::size_t i = 0; i < waypoints.size(); ++i) {
                  wp_json.push_back(json{{"x", waypoints[i].x},
                                         {"y", waypoints[i].y},
                                         {"yaw", waypoints[i].yaw},
                                         {"stop", waypoints[i].stop}});
                  if (i > 0) {
                    total_dist += std::hypot(waypoints[i].x - waypoints[i - 1].x,
                                             waypoints[i].y - waypoints[i - 1].y);
                  }
                }
                SendJson(res, json{
                                  {"status", submit ? "submitted" : "planned"},
                                  {"count", static_cast<int>(waypoints.size())},
                                  {"spacing_m", spacing_m},
                                  {"clearance_m", clearance_m},
                                  {"total_distance_m", total_dist},
                                  {"waypoints", wp_json},
                              });
              });
}

}  // namespace umeonigiri_webnav
