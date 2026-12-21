// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/map_store.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>

namespace umeonigiri_webnav {
namespace {

constexpr std::size_t kMaxNameLength = 64;

bool IsAllowedChar(char ch) {
  const auto lower = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  return std::isdigit(static_cast<unsigned char>(ch)) != 0 ||
         (lower >= 'a' && lower <= 'z') || ch == '_' || ch == '-';
}

}  // namespace

bool IsValidMapName(const std::string& name) {
  if (name.empty() || name.size() > kMaxNameLength) {
    return false;
  }
  return std::all_of(name.begin(), name.end(), IsAllowedChar);
}

std::string DefaultMapName(const std::string& world, const std::string& timestamp) {
  std::string prefix = IsValidMapName(world) ? world : "map";
  const std::size_t suffix_len = 1 + timestamp.size();
  if (suffix_len >= kMaxNameLength) {
    return timestamp.substr(0, kMaxNameLength);
  }
  const std::size_t max_prefix = kMaxNameLength - suffix_len;
  if (prefix.size() > max_prefix) {
    prefix.resize(max_prefix);
  }
  return prefix + "_" + timestamp;
}

std::string MapNameOrDefault(const std::string& requested, const std::string& world,
                             const std::string& timestamp) {
  return requested.empty() ? DefaultMapName(world, timestamp) : requested;
}

std::vector<std::string> ListMapNames(const std::string& dir) {
  std::vector<std::string> names;
  std::error_code error;
  if (!std::filesystem::is_directory(dir, error)) {
    return names;
  }
  for (const auto& entry : std::filesystem::directory_iterator(dir, error)) {
    std::error_code entry_ec;
    if (!entry.is_regular_file(entry_ec) || entry_ec) {
      continue;
    }
    if (entry.path().extension() != ".yaml") {
      continue;
    }
    names.push_back(entry.path().stem().string());
  }
  std::sort(names.begin(), names.end());
  return names;
}

std::vector<std::string> ListMapNamesMerged(const std::string& user_dir,
                                            const std::string& builtin_dir) {
  std::vector<std::string> names = ListMapNames(user_dir);
  const std::vector<std::string> builtin = ListMapNames(builtin_dir);
  names.insert(names.end(), builtin.begin(), builtin.end());
  std::sort(names.begin(), names.end());
  names.erase(std::unique(names.begin(), names.end()), names.end());
  return names;
}

bool MapExistsInDir(const std::string& dir, const std::string& name) {
  if (!IsValidMapName(name)) {
    return false;
  }
  std::error_code error;
  return std::filesystem::is_regular_file(
      std::filesystem::path(dir) / (name + ".yaml"), error);
}

std::string DefaultMapsDir() {
  if (const char* override_dir = std::getenv("MEISTER_MAPS_DIR");
      override_dir != nullptr && override_dir[0] != '\0') {
    return override_dir;
  }
  if (const char* home = std::getenv("HOME"); home != nullptr && home[0] != '\0') {
    return (std::filesystem::path(home) / ".local" / "share" / "meister" / "maps").string();
  }
  return "maps";
}

std::string DeleteMapFiles(const std::string& dir, const std::string& name) {
  if (!IsValidMapName(name)) {
    return "invalid map name";
  }
  std::error_code error;
  for (const char* extension : {".yaml", ".png", ".pgm"}) {
    std::filesystem::remove(std::filesystem::path(dir) / (name + extension), error);
    if (error) {
      return "failed to delete map files: " + error.message();
    }
  }
  return {};
}

}  // namespace umeonigiri_webnav
