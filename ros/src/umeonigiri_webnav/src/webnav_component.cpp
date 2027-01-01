// SPDX-License-Identifier: MIT
// ComposableNode wrapper for umeonigiri_webnav so WebUI runs inside the shared
// component container without a second FastDDS participant or executor thread.
#include <fcntl.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <httplib.h>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "umeonigiri_webnav/arm_worker.hpp"
#include "umeonigiri_webnav/command_worker.hpp"
#include "umeonigiri_webnav/estop_worker.hpp"
#include "umeonigiri_webnav/gamepad_worker.hpp"
#include "umeonigiri_webnav/http_app.hpp"
#include "umeonigiri_webnav/map_listener.hpp"
#include "umeonigiri_webnav/mode_worker.hpp"
#include "umeonigiri_webnav/nav_worker.hpp"
#include "umeonigiri_webnav/param_worker.hpp"
#include "umeonigiri_webnav/rosbag_worker.hpp"
#include "umeonigiri_webnav/teleop_worker.hpp"
#include "umeonigiri_webnav/vision_listener.hpp"
#include "umeonigiri_webnav/webui_bind.hpp"

namespace umeonigiri_webnav {
namespace {

constexpr const char* kDefaultBindAddress = "0.0.0.0";
// Keep 4 threads of headroom above kMaxMjpegStreams (4) without spawning excess idle threads.
constexpr std::size_t kDefaultHttpThreads = 8;

const char* ResolveBindAddress() {
  const char* from_env = std::getenv("MEISTER_WEBUI_BIND");
  return (from_env != nullptr && from_env[0] != '\0') ? from_env : kDefaultBindAddress;
}

std::size_t ResolveHttpThreadCount() {
  if (const char* env = std::getenv("MEISTER_WEBUI_THREADS"); env != nullptr && env[0] != '\0') {
    char* end = nullptr;
    const long parsed = std::strtol(env, &end, 10);
    if (end != env && *end == '\0' && parsed >= 6 && parsed <= 16) {
      return static_cast<std::size_t>(parsed);
    }
  }
  return kDefaultHttpThreads;
}

std::optional<std::filesystem::path> ResolveWebuiDir() {
  try {
    return std::filesystem::path(
               ament_index_cpp::get_package_share_directory("umeonigiri_webnav")) /
           "webui";
  } catch (const std::exception& error) {
    std::cerr << "[umeonigiri_webnav] Failed to resolve Web UI share directory: "
              << error.what() << std::endl;
    return std::nullopt;
  }
}

}  // namespace

class WebnavNode : public rclcpp::Node {
 public:
  explicit WebnavNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("umeonigiri_webnav_workers", options) {
    // Keep OpenCV single-threaded so PNG/JPEG encoding does not spawn an 8-thread pool.
    cv::setNumThreads(1);
    // Defer worker construction to a one-shot timer so shared_from_this() is valid
    // and container parallel node creation is not blocked by HTTP port binding.
    init_timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {
      init_timer_->cancel();
      Initialize();
    });
  }

  ~WebnavNode() override { Shutdown(); }

 private:
  void Initialize() {
    if (stopping_->load(std::memory_order_acquire)) {
      return;
    }
    const auto webui_dir = ResolveWebuiDir();
    if (!webui_dir) {
      return;
    }

    auto self = shared_from_this();
    map_listener_ = std::make_shared<MapListener>(self);
    vision_listener_ = std::make_shared<VisionListener>(self);

    nav_worker_ = std::make_unique<NavWorker>(self);
    arm_worker_ = std::make_unique<ArmWorker>(nav_worker_.get(), self);
    arm_worker_->Start();
    auto shared_cmd_vel_pub = self->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    command_worker_ = std::make_unique<CommandWorker>(
        nav_worker_.get(), arm_worker_.get(), self, map_listener_.get(), shared_cmd_vel_pub);
    command_worker_->Start();
    teleop_worker_ = std::make_unique<TeleopWorker>(
        nav_worker_.get(), command_worker_.get(), self, std::move(shared_cmd_vel_pub));
    teleop_worker_->Start();

    GamepadWorkerOptions gamepad_options;
    if (const char* device = std::getenv("MEISTER_GAMEPAD_DEVICE");
        device != nullptr && device[0] != '\0') {
      gamepad_options.device = device;
    }
    gamepad_worker_ = std::make_unique<GamepadWorker>(
        teleop_worker_.get(), gamepad_options, nav_worker_.get(), command_worker_.get());
    gamepad_worker_->Start();
    estop_worker_ = std::make_unique<EstopWorker>(
        self, nav_worker_.get(), command_worker_.get(), teleop_worker_.get(),
        gamepad_worker_.get());
    estop_worker_->Start();
    command_worker_->SetEstopSink(estop_worker_.get());

    mode_worker_ = std::make_unique<ModeWorker>("", self);
    param_worker_ = std::make_unique<ParamWorker>(self);
    nav_worker_->Start();
    rosbag_worker_ = std::make_unique<RosbagWorker>(
        RosbagWorker::ResolveDefaultBagRoot(*webui_dir));

    server_ = std::make_shared<httplib::Server>();
    const std::size_t http_threads = ResolveHttpThreadCount();
    server_->new_task_queue = [http_threads] { return new httplib::ThreadPool(http_threads); };
    server_->set_socket_options([](socket_t sock) {
      httplib::default_socket_options(sock);
      ::fcntl(sock, F_SETFD, FD_CLOEXEC);
    });
    RegisterRoutes(*server_, *webui_dir, *map_listener_, *nav_worker_, *vision_listener_,
                   *mode_worker_, *param_worker_, arm_worker_.get(), rosbag_worker_.get(),
                   command_worker_.get(), teleop_worker_.get(), gamepad_worker_.get(),
                   estop_worker_.get());

    const int webui_port = ResolveWebUiPort();
    // Run full Shutdown() on rclcpp shutdown to break the WebnavNode <-> worker node_ shared_ptr cycle
    // and join HTTP/worker threads cleanly when unloading the component container.
    auto weak_self = std::weak_ptr<WebnavNode>(
        std::static_pointer_cast<WebnavNode>(self));
    auto stopping = stopping_;
    rclcpp::on_shutdown([stopping, weak_self] {
      stopping->store(true, std::memory_order_release);
      if (auto node = weak_self.lock()) {
        node->Shutdown();
      }
    });

    http_thread_ = std::thread([this, webui_port] {
      const char* const bind_address = ResolveBindAddress();
      const bool bound = RetryUntilSucceeds(
          [this, bind_address, webui_port] { return server_->bind_to_port(bind_address, webui_port); },
          kBindRetryTimeout, kBindRetryInterval,
          [this] { return stopping_->load(std::memory_order_acquire) || !rclcpp::ok(); });
      if (!bound) {
        if (!stopping_->load(std::memory_order_acquire)) {
          std::cerr << "[umeonigiri_webnav] " << bind_address << ":" << webui_port
                    << " を listen できない" << std::endl;
        }
        return;
      }
      std::cout << "[umeonigiri_webnav] Web UI ready at http://localhost:" << webui_port
                << " (bind " << bind_address << ":" << webui_port << ")" << std::endl;
      server_->listen_after_bind();
    });
  }

  void Shutdown() {
    if (shutdown_done_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    stopping_->store(true, std::memory_order_release);
    if (init_timer_) {
      init_timer_->cancel();
    }
    if (vision_listener_) {
      vision_listener_->Shutdown();
    }
    if (server_) {
      server_->stop();
    }
    if (http_thread_.joinable()) {
      http_thread_.join();
    }
    if (teleop_worker_) {
      teleop_worker_->StopDrive();
    }
    if (command_worker_) {
      command_worker_->SetEstopSink(nullptr);
      command_worker_->Cancel();
    }
    if (nav_worker_) {
      nav_worker_->Stop();
    }
    if (gamepad_worker_) {
      gamepad_worker_->Stop();
    }
    if (teleop_worker_) {
      teleop_worker_->Stop();
    }
    if (estop_worker_) {
      estop_worker_->Stop();
    }
    if (command_worker_) {
      command_worker_->Stop();
    }
    if (rosbag_worker_) {
      rosbag_worker_->Stop();
    }
    if (mode_worker_) {
      mode_worker_->Stop();
    }
    if (param_worker_) {
      param_worker_->Stop();
    }
    if (arm_worker_) {
      arm_worker_->Stop();
    }
    server_.reset();
    rosbag_worker_.reset();
    param_worker_.reset();
    mode_worker_.reset();
    gamepad_worker_.reset();
    teleop_worker_.reset();
    estop_worker_.reset();
    command_worker_.reset();
    arm_worker_.reset();
    nav_worker_.reset();
    vision_listener_.reset();
    map_listener_.reset();
  }

  rclcpp::TimerBase::SharedPtr init_timer_;
  std::shared_ptr<std::atomic<bool>> stopping_{std::make_shared<std::atomic<bool>>(false)};
  std::atomic<bool> shutdown_done_{false};

  std::shared_ptr<MapListener> map_listener_;
  std::shared_ptr<VisionListener> vision_listener_;
  std::unique_ptr<NavWorker> nav_worker_;
  std::unique_ptr<ArmWorker> arm_worker_;
  std::unique_ptr<CommandWorker> command_worker_;
  std::unique_ptr<TeleopWorker> teleop_worker_;
  std::unique_ptr<GamepadWorker> gamepad_worker_;
  std::unique_ptr<EstopWorker> estop_worker_;
  std::unique_ptr<ModeWorker> mode_worker_;
  std::unique_ptr<ParamWorker> param_worker_;
  std::unique_ptr<RosbagWorker> rosbag_worker_;
  std::shared_ptr<httplib::Server> server_;
  std::thread http_thread_;
};

}  // namespace umeonigiri_webnav

RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_webnav::WebnavNode)
