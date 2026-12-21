// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/rosbag_worker.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/prctl.h>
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

// Record all operational & debugging topics (TF, LiDAR, IMU, ESP32/FOC state, odom, cmd_vel,
// SLAM map/pose, Nav2 plans/costmaps/action status, ExactPathTracker telemetry, detections,
// compressed HUD/camera images, camera_info, joint_states, arm telemetry/state/trajectory,
// sim target ground-truth poses, diagnostics, rosout) while excluding uncompressed images,
// duplicate Gazebo joint/actuator chatter, redundant costmap/footprint derivatives, and RViz/MoveIt bloat.
constexpr const char* kCommonExcludeRegex =
    "(^|/)(image_raw|image_rect|detection_image|grasp_image)$"
    "|/transition_event$"
    "|^/parameter_events$"
    "|^/bond$"
    "|^/model/[^/]+/joint_states$"
    "|^/map_metadata$"
    "|^/(local|global)_costmap/(costmap_raw|costmap_raw_updates|costmap_updates|"
    "published_footprint|.*_layer(_raw)?(_updates)?|voxel_grid|clearing_endpoints)$"
    "|^/slam_toolbox/(update|graph_visualization|scan_visualization)$"
    "|^/auto_grasp/(markers|tcp_path|planned_path)$"
    "|^/gz/(chassis|arm)/"
    "|^/gz/world/poses$"
    "|^/(monitored_planning_scene|planning_scene|planning_scene_world|"
    "attached_collision_object|display_contacts|pipeline_state|"
    "trajectory_execution_event|display_planned_path)$"
    "|^/rviz_"
    "|^/events/"
    "|/_action/(feedback|send_goal|cancel_goal|get_result)(/|$)"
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
  // MCAP zstd_fast cuts bag size by ~5x with minimal CPU overhead on Orange Pi 5 Max / Gazebo.
  return {
      "ros2",
      "bag",
      "record",
      "--all-topics",
      "-s",
      "mcap",
      "--storage-preset-profile",
      "zstd_fast",
      "--max-cache-size",
      "16777216",
      "--disable-keyboard-controls",
      "--custom-data",
      sim_mode ? "mode=sim" : "mode=real",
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
    const bool exited_clean = (result == pid_ && WIFEXITED(status) && WEXITSTATUS(status) == 0);
    const std::uint64_t bytes = DirectorySizeBytes(active_path_);
    if (exited_clean) {
      last_bag_ = active_bag_;
      last_size_bytes_ = bytes;
    } else {
      last_error_ = "ros2 bag record exited unexpectedly";
      if (bytes == 0 && !active_path_.empty()) {
        std::error_code rm_ec;
        std::filesystem::remove_all(active_path_, rm_ec);
      }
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
    const auto now = std::chrono::steady_clock::now();
    bool need_scan = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (last_size_check_.time_since_epoch().count() == 0 ||
          std::chrono::duration<double>(now - last_size_check_).count() >= 2.0) {
        need_scan = true;
      } else {
        size_bytes = cached_active_size_bytes_;
      }
    }
    if (need_scan) {
      size_bytes = DirectorySizeBytes(active_path);
      std::lock_guard<std::mutex> lock(mutex_);
      cached_active_size_bytes_ = size_bytes;
      last_size_check_ = now;
    }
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
  const auto sp = std::filesystem::space(bag_root_, ec);
  constexpr std::uintmax_t kMinFreeBytes = 2ULL * 1024ULL * 1024ULL * 1024ULL;
  if (!ec && sp.available < kMinFreeBytes) {
    last_error_ = "insufficient disk space for rosbag recording (< 2 GiB free)";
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

  int exec_pipe[2] = {-1, -1};
  if (pipe2(exec_pipe, O_CLOEXEC) != 0) {
    last_error_ = std::string("pipe2 failed: ") + std::strerror(errno);
    return last_error_;
  }
  const pid_t parent_pid = getpid();
  const pid_t child = fork();
  if (child < 0) {
    close(exec_pipe[0]);
    close(exec_pipe[1]);
    last_error_ = std::string("fork failed: ") + std::strerror(errno);
    return last_error_;
  }
  if (child == 0) {
    // Isolate process group so SIGINT cleanly flushes ros2 bag record and its children,
    // and ensure the recorder stops cleanly if the parent webnav server crashes.
    close(exec_pipe[0]);
    setpgid(0, 0);
    prctl(PR_SET_PDEATHSIG, SIGINT);
    if (getppid() != parent_pid) {
      _exit(127);
    }
    const int devnull = open("/dev/null", O_RDONLY);
    if (devnull >= 0) {
      dup2(devnull, STDIN_FILENO);
      if (devnull > STDERR_FILENO) {
        close(devnull);
      }
    }
    bool closed_fast = false;
#if defined(__linux__) && defined(__GLIBC__) && \
    (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 34))
    if (exec_pipe[1] == 3) {
      closed_fast = (close_range(4, ~0U, 0) == 0);
    } else if (exec_pipe[1] > 3) {
      closed_fast = (close_range(3, static_cast<unsigned int>(exec_pipe[1] - 1), 0) == 0 &&
                     close_range(static_cast<unsigned int>(exec_pipe[1] + 1), ~0U, 0) == 0);
    }
#endif
    if (!closed_fast) {
      for (int fd = 3; fd < static_cast<int>(max_fd); ++fd) {
        if (fd != exec_pipe[1]) {
          close(fd);
        }
      }
    }
    execvp(argv[0], argv.data());
    const int exec_err = errno;
    const ssize_t ignored = write(exec_pipe[1], &exec_err, sizeof(exec_err));
    (void)ignored;
    close(exec_pipe[1]);
    _exit(127);
  }

  close(exec_pipe[1]);
  int child_exec_err = 0;
  ssize_t nread = 0;
  struct pollfd pfd{};
  pfd.fd = exec_pipe[0];
  pfd.events = POLLIN;
  int pr = 0;
  do {
    pr = poll(&pfd, 1, 3000);
  } while (pr < 0 && errno == EINTR);
  if (pr > 0) {
    nread = read(exec_pipe[0], &child_exec_err, sizeof(child_exec_err));
  }
  close(exec_pipe[0]);
  if (pr == 0) {
    kill(-child, SIGKILL);
    kill(child, SIGKILL);
    int st = 0;
    while (waitpid(child, &st, 0) < 0 && errno == EINTR) {
    }
    last_error_ = "timed out waiting for ros2 bag exec";
    return last_error_;
  }
  if (nread == static_cast<ssize_t>(sizeof(child_exec_err)) && child_exec_err != 0) {
    int st = 0;
    waitpid(child, &st, 0);
    last_error_ = std::string("execvp(ros2) failed: ") + std::strerror(child_exec_err);
    return last_error_;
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

  auto send_signal = [target](int sig) {
    if (kill(-target, sig) < 0 && errno == ESRCH) {
      kill(target, sig);
    }
  };

  // SIGINT triggers rosbag2 graceful metadata.yaml flush and clean DB close.
  send_signal(SIGINT);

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
  bool forced_kill = false;
  if (!exited) {
    send_signal(SIGTERM);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    int status = 0;
    const pid_t term_res = waitpid(target, &status, WNOHANG);
    if (term_res != target && !(term_res < 0 && errno == ECHILD)) {
      forced_kill = true;
      send_signal(SIGKILL);
      while (waitpid(target, &status, 0) < 0 && errno == EINTR) {
      }
    }
  }

  const std::uint64_t size_bytes = DirectorySizeBytes(bag_path);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_bag_ = std::move(bag_name);
    last_size_bytes_ = size_bytes;
    if (forced_kill) {
      last_error_ = "rosbag recorder required SIGKILL (metadata may be incomplete)";
    }
    pid_ = -1;
    active_bag_.clear();
    active_path_.clear();
    stopping_ = false;
  }
  return "";
}

}  // namespace umeonigiri_webnav
