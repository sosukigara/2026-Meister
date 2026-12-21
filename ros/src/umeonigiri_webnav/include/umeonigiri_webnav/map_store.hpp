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

// Returns the sorted union of user-saved and read-only built-in maps (user wins on duplicates).
std::vector<std::string> ListMapNamesMerged(const std::string& user_dir,
                                            const std::string& builtin_dir);

// True when <dir>/<name>.yaml exists.
bool MapExistsInDir(const std::string& dir, const std::string& name);

// Default writable map directory: $MEISTER_MAPS_DIR, else $HOME/.local/share/meister/maps,
// falling back to "maps" when neither environment variable is available.
std::string DefaultMapsDir();

// Removes .yaml, .png, and .pgm (map_saver output depends on image_format).
std::string DeleteMapFiles(const std::string& dir, const std::string& name);

}  // namespace umeonigiri_webnav
