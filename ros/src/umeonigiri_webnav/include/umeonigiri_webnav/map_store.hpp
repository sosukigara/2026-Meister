// SPDX-License-Identifier: MIT
#pragma once

#include <string>
#include <vector>

namespace umeonigiri_webnav {

// Allows [A-Za-z0-9_-], 1-64 chars (prevents path traversal).
bool IsValidMapName(const std::string& name);

std::string DefaultMapName(const std::string& world, const std::string& timestamp);

// Passing an empty name to map_saver writes to the directory itself.
std::string MapNameOrDefault(const std::string& requested, const std::string& world,
                             const std::string& timestamp);

std::vector<std::string> ListMapNames(const std::string& dir);

// Removes .yaml, .png, and .pgm (map_saver output depends on image_format).
std::string DeleteMapFiles(const std::string& dir, const std::string& name);

}  // namespace umeonigiri_webnav
