// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/http_support.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iterator>
#include <map>
#include <system_error>
#include <utility>

namespace umeonigiri_webnav {
namespace {

// Bounds memory if a client requests arbitrary paths.
constexpr std::size_t kMaxCachedFiles = 64;

std::string Trim(std::string value) {
  const auto visible = [](unsigned char c) { return std::isspace(c) == 0; };
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), visible));
  value.erase(std::find_if(value.rbegin(), value.rend(), visible).base(), value.end());
  return value;
}

// Extracts opaque-tag; strips case-insensitive W/ and quotes, keeping unquoted legacy tags.
std::optional<std::string> OpaqueTag(std::string candidate) {
  candidate = Trim(std::move(candidate));
  if (candidate.size() >= 2 &&
      (candidate.compare(0, 2, "W/") == 0 || candidate.compare(0, 2, "w/") == 0)) {
    candidate = Trim(candidate.substr(2));
  }
  if (candidate.size() >= 2 && candidate.front() == '"' && candidate.back() == '"') {
    return candidate.substr(1, candidate.size() - 2);
  }
  if (candidate.empty()) {
    return std::nullopt;
  }
  return candidate;
}

}  // namespace

void SendJson(httplib::Response& res, const nlohmann::json& payload, int status) {
  res.status = status;
  // Replace invalid UTF-8 sequences instead of throwing json::type_error on OS/ROS strings.
  res.set_content(payload.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace),
                  "application/json");
}

bool ExtractFiniteDouble(const nlohmann::json& obj, const char* key, double* out) {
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

std::string MimeTypeOf(const std::filesystem::path& path) {
  static const std::map<std::string, std::string> kTypes = {
      {".css", "text/css; charset=utf-8"},
      {".html", "text/html; charset=utf-8"},
      {".ico", "image/x-icon"},
      {".js", "text/javascript; charset=utf-8"},
      {".json", "application/json"},
      {".mjs", "text/javascript; charset=utf-8"},
      {".png", "image/png"},
      {".svg", "image/svg+xml"},
      {".txt", "text/plain; charset=utf-8"},
  };
  std::string extension = path.extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const auto found = kTypes.find(extension);
  return found == kTypes.end() ? "application/octet-stream" : found->second;
}

bool IsInside(const std::filesystem::path& root, const std::filesystem::path& target) {
  if (root.empty() || target == root) {
    return false;
  }
  const std::string root_str = root.string();
  const std::string target_str = target.string();
  if (root_str == "/") {
    return target_str.size() > 1 && target_str.front() == '/';
  }
  return target_str.size() > root_str.size() &&
         target_str.compare(0, root_str.size(), root_str) == 0 &&
         target_str[root_str.size()] == '/';
}

std::string EntityTag(const std::string& version) { return '"' + version + '"'; }

bool EtagMatches(const std::optional<std::string>& header, const std::string& etag) {
  // RFC 9110 13.1.2 weak comparison; also accepts unquoted legacy ETags.
  if (!header || header->empty()) {
    return false;
  }
  const std::optional<std::string> target = OpaqueTag(etag);
  if (!target) {
    return false;
  }
  std::size_t start = 0;
  while (true) {
    const std::size_t comma = header->find(',', start);
    const std::string element = header->substr(
        start, comma == std::string::npos ? std::string::npos : comma - start);
    const std::optional<std::string> tag = OpaqueTag(element);
    if (tag && (*tag == "*" || *tag == *target)) {
      return true;
    }
    if (comma == std::string::npos) {
      return false;
    }
    start = comma + 1;
  }
}

std::optional<std::string> JoinedIfNoneMatch(const httplib::Request& req) {
  const std::size_t count = req.get_header_value_count("If-None-Match");
  if (count == 0) {
    return std::nullopt;
  }
  std::string joined = req.get_header_value("If-None-Match", 0);
  for (std::size_t i = 1; i < count; ++i) {
    joined += ',';
    joined += req.get_header_value("If-None-Match", i);
  }
  return joined;
}

StaticFiles::StaticFiles(std::filesystem::path webui_dir) {
  std::error_code error;
  root_ = std::filesystem::weakly_canonical(webui_dir, error);
  if (error) {
    root_.clear();
  }
}

void StaticFiles::Serve(httplib::Response& res, const std::string& request_path,
                        const std::optional<std::string>& if_none_match) {
  if (request_path.size() < 2 || request_path.front() != '/' ||
      request_path.find('\0') != std::string::npos) {
    res.status = 404;
    return;
  }
  // Lexical check only so --symlink-install symlinks under webui_dir remain servable.
  const std::filesystem::path relative =
      std::filesystem::path(request_path.substr(1)).lexically_normal();
  if (relative.empty() || relative.is_absolute()) {
    res.status = 404;
    return;
  }
  const std::filesystem::path target = (root_ / relative).lexically_normal();
  if (!IsInside(root_, target)) {
    res.status = 404;
    return;
  }
  const std::optional<Entry> entry = Load(target, relative.generic_string());
  if (!entry) {
    res.status = 404;
    return;
  }
  res.set_header("ETag", entry->etag);
  res.set_header("Cache-Control", "no-cache");
  if (EtagMatches(if_none_match, entry->etag)) {
    res.status = 304;
    return;
  }
  res.set_content(*entry->body, MimeTypeOf(target));
}

std::optional<StaticFiles::Entry> StaticFiles::Load(const std::filesystem::path& target,
                                                    const std::string& key) {
  std::error_code error;
  if (!std::filesystem::is_regular_file(target, error) || error) {
    return std::nullopt;
  }
  const std::filesystem::file_time_type mtime =
      std::filesystem::last_write_time(target, error);
  if (error) {
    return std::nullopt;
  }
  const std::uintmax_t size = std::filesystem::file_size(target, error);
  if (error || size > 16ULL * 1024ULL * 1024ULL) {
    return std::nullopt;
  }
  {
    std::lock_guard<std::mutex> lock(lock_);
    const auto found = entries_.find(key);
    if (found != entries_.end() && found->second.mtime == mtime &&
        found->second.size == size) {
      return found->second;
    }
  }
  std::ifstream file(target, std::ios::binary);
  if (!file) {
    return std::nullopt;
  }
  // ETag uses (mtime, size) to avoid hashing file contents on every check.
  Entry entry;
  entry.mtime = mtime;
  entry.size = size;
  entry.etag = EntityTag(std::to_string(mtime.time_since_epoch().count()) + "-" +
                         std::to_string(size));
  entry.body = std::make_shared<const std::string>(std::istreambuf_iterator<char>(file),
                                                   std::istreambuf_iterator<char>());
  if (file.bad()) {
    return std::nullopt;
  }
  {
    std::lock_guard<std::mutex> lock(lock_);
    if (entries_.size() >= kMaxCachedFiles) {
      entries_.clear();
    }
    entries_[key] = entry;
  }
  return entry;
}

}  // namespace umeonigiri_webnav
