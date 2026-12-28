// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/robot_model_routes.hpp"

#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace umeonigiri_webnav {
namespace {

std::optional<std::string> ReadBinaryFile(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return std::nullopt;
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

std::string TryShareDir() {
  try {
    return ament_index_cpp::get_package_share_directory("umeonigiri_description");
  } catch (const std::exception&) {
    return "";
  }
}

}  // namespace

void RegisterRobotModelRoutes(httplib::Server& server) {
  const auto share_dir = std::make_shared<std::string>(TryShareDir());

  server.Get("/api/robot/urdf",
             [share_dir](const httplib::Request&, httplib::Response& res) {
               if (share_dir->empty()) {
                 res.status = 404;
                 return;
               }
               const auto data = ReadBinaryFile(
                   std::filesystem::path(*share_dir) / "urdf" / "robot_full.urdf");
               if (!data) {
                 res.status = 404;
                 return;
               }
               res.set_header("Cache-Control", "no-cache");
               res.set_content(*data, "application/xml; charset=utf-8");
             });

  // Regex whitelist keeps traversal out of the mesh directory.
  server.Get(R"(/api/robot/meshes/([A-Za-z0-9_]+\.stl))",
             [share_dir](const httplib::Request& req, httplib::Response& res) {
               if (share_dir->empty()) {
                 res.status = 404;
                 return;
               }
               const auto data = ReadBinaryFile(
                   std::filesystem::path(*share_dir) / "meshes" / req.matches[1].str());
               if (!data) {
                 res.status = 404;
                 return;
               }
               res.set_header("Cache-Control", "public, max-age=3600");
               res.set_content(*data, "model/stl");
             });
}

}  // namespace umeonigiri_webnav
