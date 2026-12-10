// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_HTTP_SUPPORT_HPP_
#define UMEONIGIRI_WEBNAV_HTTP_SUPPORT_HPP_

#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

#include <httplib.h>
#include <nlohmann/json.hpp>

namespace umeonigiri_webnav {

void SendJson(httplib::Response& res, const nlohmann::json& payload, int status = 200);

// Returns true only for a finite JSON number; leaves *out untouched otherwise.
bool ExtractFiniteDouble(const nlohmann::json& obj, const char* key, double* out);

std::string MimeTypeOf(const std::filesystem::path& path);

// Returns false when target == root.
bool IsInside(const std::filesystem::path& root, const std::filesystem::path& target);

std::string EntityTag(const std::string& version);

bool EtagMatches(const std::optional<std::string>& header, const std::string& etag);

// Joins all If-None-Match header lines per RFC 9110 5.2.
std::optional<std::string> JoinedIfNoneMatch(const httplib::Request& req);

class StaticFiles {
 public:
  explicit StaticFiles(std::filesystem::path webui_dir);

  // Lexical ".." check only; symlinks are followed (needed for --symlink-install).
  void Serve(httplib::Response& res, const std::string& request_path,
             const std::optional<std::string>& if_none_match);

 private:
  struct Entry {
    std::filesystem::file_time_type mtime{};
    std::uintmax_t size = 0;
    std::string etag;
    std::shared_ptr<const std::string> body;
  };

  std::optional<Entry> Load(const std::filesystem::path& target, const std::string& key);

  std::filesystem::path root_;
  std::mutex lock_;
  std::unordered_map<std::string, Entry> entries_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_HTTP_SUPPORT_HPP_
