// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/rosbag_worker.hpp"

#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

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

// Record every active topic (TF, LiDAR, IMU, odom, cmd_vel, SLAM map, Nav2 plans/costmaps,
// detections, compressed HUD images, joint_states, arm telemetry/trajectories, action states,
// rosout, diagnostics) while excluding only raw uncompressed RGB streams and RViz/MoveIt
// display bloat so analysis bags stay complete yet lightweight and drop-free.
constexpr const char* kExcludeRegex =
    "(^|/)(image_raw|detection_image)$"
    "|^/auto_grasp/(markers|tcp_path|planned_path)$"
    "|^/gz/arm/joint_states$"
    "|^/gz/world/poses$"
    "|^/(monitored_planning_scene|planning_scene|planning_scene_world|"
    "attached_collision_object|display_contacts|pipeline_state|"
    "trajectory_execution_event|display_planned_path)$"
    "|^/rviz_"
    "|^/events/"
    "|^/(move_action|execute_trajectory|pickup|place)/_action/"
    "|/_action/(send_goal|cancel_goal|get_result)/"
    "|/_buf(_cpu|/|$)"
    "|^/rosbag2_recorder/";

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

std::string TimestampBagName(const std::string& label) {
  const std::time_t now = std::time(nullptr);
  std::tm tm_local{};
  localtime_r(&now, &tm_local);
  std::ostringstream oss;
  oss << "meister_" << std::put_time(&tm_local, "%Y%m%d_%H%M%S");
  const std::string clean = SanitizeLabel(label);
  if (!clean.empty()) {
    oss << "_" << clean;
  }
  return oss.str();
}

}  // namespace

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
    if (std::filesystem::exists(cur / "launch.sh", ec) ||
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
  if (pid_ <= 0) return;
  int status = 0;
  const pid_t result = waitpid(pid_, &status, WNOHANG);
  if (result == pid_) {
    last_bag_ = active_bag_;
    last_size_bytes_ = DirectorySizeBytes(active_path_);
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
      last_error_ = "ros2 bag record exited unexpectedly";
    }
    pid_ = -1;
    active_bag_.clear();
    active_path_.clear();
  }
}

nlohmann::json RosbagWorker::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  ReapIfExitedLocked();
  const bool recording = pid_ > 0;
  double elapsed_sec = 0.0;
  std::uint64_t size_bytes = last_size_bytes_;
  if (recording) {
    elapsed_sec = std::chrono::duration<double>(
                      std::chrono::steady_clock::now() - started_at_)
                      .count();
    size_bytes = DirectorySizeBytes(active_path_);
  }
  return nlohmann::json{
      {"available", true},
      {"recording", recording},
      {"bag_dir", bag_root_.string()},
      {"active_bag", active_bag_},
      {"elapsed_sec", elapsed_sec},
      {"size_bytes", size_bytes},
      {"last_bag", last_bag_},
      {"last_error", last_error_},
  };
}

std::string RosbagWorker::Start(const std::string& label) {
  std::lock_guard<std::mutex> lock(mutex_);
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

  const std::string bag_name = TimestampBagName(label);
  const std::filesystem::path bag_path = bag_root_ / bag_name;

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
      close(devnull);
    }
    const std::string out_arg = bag_path.string();
    std::vector<char*> argv;
    argv.push_back(const_cast<char*>("ros2"));
    argv.push_back(const_cast<char*>("bag"));
    argv.push_back(const_cast<char*>("record"));
    argv.push_back(const_cast<char*>("-a"));
    argv.push_back(const_cast<char*>("--include-hidden-topics"));
    argv.push_back(const_cast<char*>("-o"));
    argv.push_back(const_cast<char*>(out_arg.c_str()));
    argv.push_back(const_cast<char*>("--exclude-regex"));
    argv.push_back(const_cast<char*>(kExcludeRegex));
    argv.push_back(nullptr);
    execvp("ros2", argv.data());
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
  std::lock_guard<std::mutex> lock(mutex_);
  ReapIfExitedLocked();
  if (pid_ <= 0) {
    return "rosbag recording is not running";
  }

  const pid_t target = pid_;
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
    if (waitpid(target, &status, WNOHANG) != target) {
      kill(-target, SIGKILL);
      waitpid(target, &status, 0);
    }
  }

  last_bag_ = active_bag_;
  last_size_bytes_ = DirectorySizeBytes(active_path_);
  pid_ = -1;
  active_bag_.clear();
  active_path_.clear();
  return "";
}

}  // namespace umeonigiri_webnav
