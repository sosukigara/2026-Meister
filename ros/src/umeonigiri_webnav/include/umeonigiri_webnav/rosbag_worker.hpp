// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_ROSBAG_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_ROSBAG_WORKER_HPP_

#include <sys/types.h>

#include <chrono>
#include <filesystem>
#include <mutex>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

// Manages an asynchronous `ros2 bag record` child process storing analysis bags
// under `<repo_root>/ROSBAG/` with all navigation, SLAM, sensor, arm, and
// compressed vision HUD topics included.
class RosbagWorker : public RosbagSink {
 public:
  explicit RosbagWorker(std::filesystem::path bag_root);
  ~RosbagWorker() override;

  RosbagWorker(const RosbagWorker&) = delete;
  RosbagWorker& operator=(const RosbagWorker&) = delete;

  nlohmann::json Status() const override;
  std::string Start(const std::string& label = "") override;
  std::string Stop() override;
  nlohmann::json ListBags() const override;
  std::optional<std::filesystem::path> ResolveBagPath(const std::string& name) const override;
  bool IsBagRecording(const std::string& name) const override;

  // Validates a bag directory name (alphanumeric, '.', '_', '-', no path separators).
  static bool IsValidBagName(const std::string& name);

  // Resolves `<repo_root>/ROSBAG` from env or package share directory.
  static std::filesystem::path ResolveDefaultBagRoot(const std::filesystem::path& hint_dir);

  // Detects whether the stack is running in simulation ("sim") or real hardware ("real").
  static bool IsSimModeFromEnv();

  // Returns the automatic exclude-regex tuned for simulation or real-hardware topics.
  static std::string BuildExcludeRegex(bool sim_mode);

  // Builds the `ros2 bag record` argv list for the given output path and mode.
  static std::vector<std::string> BuildRecordArgs(const std::filesystem::path& bag_path,
                                                  bool sim_mode);

 private:
  void ReapIfExitedLocked() const;
  static std::uint64_t DirectorySizeBytes(const std::filesystem::path& dir);

  std::filesystem::path bag_root_;
  mutable std::mutex mutex_;
  mutable bool stopping_ = false;
  mutable pid_t pid_ = -1;
  mutable std::string active_bag_;
  mutable std::filesystem::path active_path_;
  mutable std::chrono::steady_clock::time_point started_at_{};
  mutable std::string last_bag_;
  mutable std::uint64_t last_size_bytes_ = 0;
  mutable std::string last_error_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_ROSBAG_WORKER_HPP_
