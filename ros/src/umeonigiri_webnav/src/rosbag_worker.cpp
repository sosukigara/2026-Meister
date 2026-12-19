// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/rosbag_worker.hpp"

#include <fcntl.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <thread>
#include <vector>

namespace umeonigiri_webnav {
namespace {

// Record active operational topics automatically (TF, LiDAR, IMU, ESP32/FOC state, odom, cmd_vel,
// SLAM map/pose, Nav2 plans/costmaps, detections, compressed HUD/camera images, camera_info,
// joint_states, arm telemetry/state, diagnostics, rosout) while excluding uncompressed RGB images,
// lifecycle/parameter chatter, redundant raw/update costmaps, and RViz/MoveIt/Gazebo display bloat.
constexpr const char* kCommonExcludeRegex =
    "(^|/)(image_raw|image_rect|detection_image|grasp_image)$"
    "|/transition_event$"
    "|^/parameter_events$"
    "|^/bond$"
    "|^/(local|global)_costmap/(costmap_raw|costmap_raw_updates|costmap_updates|"
    ".*_layer(_raw)?(_updates)?|voxel_grid|clearing_endpoints)$"
    "|^/slam_toolbox/(update|graph_visualization|scan_visualization)$"
    "|^/auto_grasp/(markers|tcp_path|planned_path)$"
    "|^/gz/arm/(joint_states|attach/|detach/)"
    "|^/gz/world/poses$"
    "|^/(monitored_planning_scene|planning_scene|planning_scene_world|"
    "attached_collision_object|display_contacts|pipeline_state|"
    "trajectory_execution_event|display_planned_path)$"
    "|^/rviz_"
    "|^/events/"
    "|/_action/"
    "|/_buf(_cpu|/|$)"
    "|^/rosbag2_recorder/";

// Real-hardware bags do not need simulation clock or Gazebo bridge topics.
constexpr const char* kRealOnlyExcludeRegex = "|^/clock$|^/gz/";

std::string SanitizeLabel(const std::string& raw) {
  std::string out;
  out.reserve(raw.size());
  for (unsigned char ch : raw) {
    if (std::isalnum(ch) || ch == '_' || ch == '-') {
      out.push_back(static_cast<char>(ch));
    }
    if (out.size() >= 40) break;
  }
  return out;
}

std::string TimestampBagName(const std::string& label, bool sim_mode) {
  const std::time_t now = std::time(nullptr);
  std::tm tm_local{};
  localtime_r(&now, &tm_local);
  std::ostringstream oss;
  oss << "meister_" << (sim_mode ? "sim_" : "real_")
      << std::put_time(&tm_local, "%Y%m%d_%H%M%S");
  const std::string clean = SanitizeLabel(label);
  if (!clean.empty()) {
    oss << "_" << clean;
  }
  return oss.str();
}

}  // namespace

bool RosbagWorker::IsSimModeFromEnv() {
  if (const char* run_mode = std::getenv("MEISTER_RUN_MODE");
      run_mode != nullptr && run_mode[0] != '\0') {
    return std::strcmp(run_mode, "sim") == 0 || std::strcmp(run_mode, "gazebo") == 0;
  }
  for (const char* env_name : {"MEISTAR_USE_SIM_TIME", "MEISTER_USE_SIM_TIME"}) {
    if (const char* use_sim = std::getenv(env_name);
        use_sim != nullptr && use_sim[0] != '\0') {
      return std::strcmp(use_sim, "true") == 0 || std::strcmp(use_sim, "1") == 0;
    }
  }
  return false;
}

std::string RosbagWorker::BuildExcludeRegex(bool sim_mode) {
  std::string regex(kCommonExcludeRegex);
  if (!sim_mode) {
    regex += kRealOnlyExcludeRegex;
  }
  return regex;
}

std::vector<std::string> RosbagWorker::BuildRecordArgs(const std::filesystem::path& bag_path,
                                                       bool sim_mode) {
  // Use --all-topics (not -a/--all) so ROS 2 Jazzy does not subscribe to service event topics.
  return {
      "ros2",
      "bag",
      "record",
      "--all-topics",
      "-o",
      bag_path.string(),
      "--exclude-regex",
      BuildExcludeRegex(sim_mode),
  };
}

std::filesystem::path RosbagWorker::ResolveDefaultBagRoot(const std::filesystem::path& hint_dir) {
  if (const char* env_dir = std::getenv("MEISTER_ROSBAG_DIR");
      env_dir != nullptr && env_dir[0] != '\0') {
    return std::filesystem::path(env_dir);
  }
  std::error_code ec;
  std::filesystem::path cur = std::filesystem::weakly_canonical(hint_dir, ec);
  if (ec || cur.empty()) {
    cur = hint_dir;
  }
  for (int depth = 0; depth < 10 && !cur.empty(); ++depth) {
    // Match regular files only so a package's share/<pkg>/launch/ directory is skipped.
    if (std::filesystem::is_regular_file(cur / "launch", ec) ||
        std::filesystem::is_regular_file(cur / "launch.sh", ec) ||
        std::filesystem::exists(cur / ".git", ec)) {
      return cur / "ROSBAG";
    }
    const auto parent = cur.parent_path();
    if (parent == cur) break;
    cur = parent;
  }
  return std::filesystem::current_path(ec) / "ROSBAG";
}

RosbagWorker::RosbagWorker(std::filesystem::path bag_root) : bag_root_(std::move(bag_root)) {}

RosbagWorker::~RosbagWorker() {
  Stop();
}

std::uint64_t RosbagWorker::DirectorySizeBytes(const std::filesystem::path& dir) {
  std::error_code ec;
  if (!std::filesystem::exists(dir, ec) || !std::filesystem::is_directory(dir, ec)) {
    return 0;
  }
  std::uint64_t total = 0;
  for (const auto& entry : std::filesystem::recursive_directory_iterator(
           dir, std::filesystem::directory_options::skip_permission_denied, ec)) {
    if (ec) break;
    if (entry.is_regular_file(ec)) {
      const auto sz = entry.file_size(ec);
      if (!ec) total += sz;
    }
  }
  return total;
}

void RosbagWorker::ReapIfExitedLocked() const {
  if (pid_ <= 0 || stopping_) return;
  int status = 0;
  const pid_t result = waitpid(pid_, &status, WNOHANG);
  if (result == pid_ || (result < 0 && errno == ECHILD)) {
    last_bag_ = active_bag_;
    last_size_bytes_ = DirectorySizeBytes(active_path_);
    if (result == pid_ && (!WIFEXITED(status) || WEXITSTATUS(status) != 0)) {
      last_error_ = "ros2 bag record exited unexpectedly";
    }
    pid_ = -1;
    active_bag_.clear();
    active_path_.clear();
  }
}

nlohmann::json RosbagWorker::Status() const {
  bool recording = false;
  double elapsed_sec = 0.0;
  std::uint64_t size_bytes = 0;
  std::string active_bag;
  std::filesystem::path active_path;
  std::string last_bag;
  std::string last_error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ReapIfExitedLocked();
    recording = pid_ > 0;
    size_bytes = last_size_bytes_;
    active_bag = active_bag_;
    active_path = active_path_;
    last_bag = last_bag_;
    last_error = last_error_;
    if (recording) {
      elapsed_sec = std::max(0.0, std::chrono::duration<double>(
                                      std::chrono::steady_clock::now() - started_at_)
                                      .count());
    }
  }
  if (recording && !active_path.empty()) {
    size_bytes = DirectorySizeBytes(active_path);
  }
  const bool sim_mode = IsSimModeFromEnv();
  return nlohmann::json{
      {"available", true},
      {"recording", recording},
      {"mode", sim_mode ? "sim" : "real"},
      {"bag_dir", bag_root_.string()},
      {"active_bag", active_bag},
      {"elapsed_sec", elapsed_sec},
      {"size_bytes", size_bytes},
      {"last_bag", last_bag},
      {"last_error", last_error},
  };
}

std::string RosbagWorker::Start(const std::string& label) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_) {
    return "rosbag recording is stopping";
  }
  ReapIfExitedLocked();
  if (pid_ > 0) {
    return "rosbag recording is already running";
  }

  std::error_code ec;
  std::filesystem::create_directories(bag_root_, ec);
  if (ec) {
    last_error_ = "failed to create ROSBAG directory: " + ec.message();
    return last_error_;
  }

  const bool sim_mode = IsSimModeFromEnv();
  const std::string base_name = TimestampBagName(label, sim_mode);
  std::string bag_name = base_name;
  std::filesystem::path bag_path = bag_root_ / bag_name;
  for (int suffix = 1; std::filesystem::exists(bag_path, ec) && suffix < 1000; ++suffix) {
    bag_name = base_name + "_" + std::to_string(suffix);
    bag_path = bag_root_ / bag_name;
  }
  if (std::filesystem::exists(bag_path, ec)) {
    last_error_ = "failed to allocate unique rosbag directory name";
    return last_error_;
  }
  const std::vector<std::string> record_args = BuildRecordArgs(bag_path, sim_mode);
  std::vector<char*> argv;
  argv.reserve(record_args.size() + 1);
  for (const auto& arg : record_args) {
    argv.push_back(const_cast<char*>(arg.c_str()));
  }
  argv.push_back(nullptr);
  long max_fd = sysconf(_SC_OPEN_MAX);
  if (max_fd <= 0 || max_fd > 4096) {
    max_fd = 4096;
  }

  const pid_t child = fork();
  if (child < 0) {
    last_error_ = std::string("fork failed: ") + std::strerror(errno);
    return last_error_;
  }
  if (child == 0) {
    // Isolate process group so SIGINT cleanly flushes ros2 bag record and its children.
    setpgid(0, 0);
    const int devnull = open("/dev/null", O_RDONLY);
    if (devnull >= 0) {
      dup2(devnull, STDIN_FILENO);
      if (devnull > STDERR_FILENO) {
        close(devnull);
      }
    }
    for (int fd = 3; fd < static_cast<int>(max_fd); ++fd) {
      close(fd);
    }
    execvp(argv[0], argv.data());
    _exit(127);
  }

  setpgid(child, child);
  pid_ = child;
  active_bag_ = bag_name;
  active_path_ = bag_path;
  started_at_ = std::chrono::steady_clock::now();
  last_error_.clear();
  return "";
}

std::string RosbagWorker::Stop() {
  pid_t target = -1;
  std::string bag_name;
  std::filesystem::path bag_path;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) {
      return "rosbag recording is already stopping";
    }
    ReapIfExitedLocked();
    if (pid_ <= 0) {
      return "rosbag recording is not running";
    }
    stopping_ = true;
    target = pid_;
    bag_name = active_bag_;
    bag_path = active_path_;
  }

  // SIGINT triggers rosbag2 graceful metadata.yaml flush and clean DB close.
  kill(-target, SIGINT);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  bool exited = false;
  while (std::chrono::steady_clock::now() < deadline) {
    int status = 0;
    const pid_t res = waitpid(target, &status, WNOHANG);
    if (res == target || (res < 0 && errno == ECHILD)) {
      exited = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (!exited) {
    kill(-target, SIGTERM);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    int status = 0;
    const pid_t term_res = waitpid(target, &status, WNOHANG);
    if (term_res != target && !(term_res < 0 && errno == ECHILD)) {
      kill(-target, SIGKILL);
      while (waitpid(target, &status, 0) < 0 && errno == EINTR) {
      }
    }
  }

  const std::uint64_t size_bytes = DirectorySizeBytes(bag_path);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_bag_ = std::move(bag_name);
    last_size_bytes_ = size_bytes;
    pid_ = -1;
    active_bag_.clear();
    active_path_.clear();
    stopping_ = false;
  }
  return "";
}

bool RosbagWorker::IsValidBagName(const std::string& name) {
  if (name.empty() || name.size() > 128 || name.front() == '.') {
    return false;
  }
  for (unsigned char ch : name) {
    if (!(std::isalnum(ch) || ch == '_' || ch == '-' || ch == '.')) {
      return false;
    }
  }
  return name.find("..") == std::string::npos;
}

bool RosbagWorker::IsBagRecording(const std::string& name) const {
  std::string clean = name;
  if (clean.size() > 4 && clean.compare(clean.size() - 4, 4, ".tar") == 0) {
    clean.resize(clean.size() - 4);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  ReapIfExitedLocked();
  return pid_ > 0 && active_bag_ == clean;
}

std::optional<std::filesystem::path> RosbagWorker::ResolveBagPath(const std::string& name) const {
  std::string clean = name;
  if (clean.size() > 4 && clean.compare(clean.size() - 4, 4, ".tar") == 0) {
    clean.resize(clean.size() - 4);
  }
  if (!IsValidBagName(clean)) {
    return std::nullopt;
  }
  std::error_code ec;
  const auto root_canon = std::filesystem::weakly_canonical(bag_root_, ec);
  if (ec || root_canon.empty()) {
    return std::nullopt;
  }
  const auto candidate = std::filesystem::weakly_canonical(bag_root_ / clean, ec);
  if (ec || candidate.empty() || !std::filesystem::is_directory(candidate, ec)) {
    return std::nullopt;
  }
  const std::string root_str = root_canon.string();
  const std::string cand_str = candidate.string();
  if (cand_str.size() <= root_str.size() ||
      cand_str.compare(0, root_str.size(), root_str) != 0 ||
      cand_str[root_str.size()] != '/') {
    return std::nullopt;
  }
  return candidate;
}

nlohmann::json RosbagWorker::ListBags() const {
  std::string active_name;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ReapIfExitedLocked();
    if (pid_ > 0) {
      active_name = active_bag_;
    }
  }

  struct BagItem {
    std::string name;
    std::uint64_t size_bytes = 0;
    std::size_t file_count = 0;
    std::int64_t mtime_sec = 0;
    bool recording = false;
  };

  std::vector<BagItem> items;
  std::error_code ec;
  if (std::filesystem::exists(bag_root_, ec) && std::filesystem::is_directory(bag_root_, ec)) {
    for (const auto& entry : std::filesystem::directory_iterator(
             bag_root_, std::filesystem::directory_options::skip_permission_denied, ec)) {
      if (ec) break;
      if (!entry.is_directory(ec) || entry.is_symlink(ec)) continue;
      const std::string name = entry.path().filename().string();
      if (!IsValidBagName(name)) continue;

      BagItem item;
      item.name = name;
      item.recording = (!active_name.empty() && active_name == name);
      struct stat dir_st{};
      if (::stat(entry.path().c_str(), &dir_st) == 0) {
        item.mtime_sec = static_cast<std::int64_t>(dir_st.st_mtime);
      }

      std::error_code walk_ec;
      for (const auto& f : std::filesystem::recursive_directory_iterator(
               entry.path(), std::filesystem::directory_options::skip_permission_denied, walk_ec)) {
        if (walk_ec) break;
        if (f.is_symlink(walk_ec) || !f.is_regular_file(walk_ec)) continue;
        struct stat st{};
        if (::stat(f.path().c_str(), &st) == 0 && S_ISREG(st.st_mode)) {
          item.size_bytes += static_cast<std::uint64_t>(st.st_size);
          ++item.file_count;
          if (static_cast<std::int64_t>(st.st_mtime) > item.mtime_sec) {
            item.mtime_sec = static_cast<std::int64_t>(st.st_mtime);
          }
        }
      }
      if (item.file_count == 0 && !item.recording) continue;
      items.push_back(std::move(item));
    }
  }

  std::sort(items.begin(), items.end(), [](const BagItem& a, const BagItem& b) {
    if (a.mtime_sec != b.mtime_sec) return a.mtime_sec > b.mtime_sec;
    return a.name > b.name;
  });

  nlohmann::json out = nlohmann::json::array();
  for (const auto& item : items) {
    out.push_back(nlohmann::json{
        {"name", item.name},
        {"size_bytes", item.size_bytes},
        {"file_count", item.file_count},
        {"mtime_sec", item.mtime_sec},
        {"recording", item.recording},
        {"download_url", "/api/rosbag/download/" + item.name + ".tar"},
    });
  }
  return out;
}

}  // namespace umeonigiri_webnav
