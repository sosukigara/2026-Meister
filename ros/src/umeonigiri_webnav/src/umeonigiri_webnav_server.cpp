// SPDX-License-Identifier: MIT
// Map/vision listeners share a dedicated executor; NavWorker/ModeWorker/ParamWorker own theirs.
#include <fcntl.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <httplib.h>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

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

namespace {

using umeonigiri_webnav::ResolveWebUiPort;

// Bind all interfaces for LAN access; override with MEISTER_WEBUI_BIND=127.0.0.1 if needed.
constexpr const char* kBindAddress = "0.0.0.0";

const char* BindAddress() {
  const char* from_env = std::getenv("MEISTER_WEBUI_BIND");
  return (from_env != nullptr && from_env[0] != '\0') ? from_env : kBindAddress;
}

std::optional<std::filesystem::path> WebuiDir() {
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

int main(int argc, char** argv) {
  const std::optional<std::filesystem::path> webui_dir = WebuiDir();
  if (!webui_dir) {
    return 1;
  }

  // Keep OpenCV single-threaded so PNG/JPEG encoding does not contend with A76 big cores.
  cv::setNumThreads(1);
  rclcpp::init(argc, argv);

  // Share one ROS node across map/vision listeners and lightweight workers to avoid
  // extra DDS participants, discovery traffic, and FastDDS threads on Orange Pi.
  auto shared_worker_node = std::make_shared<rclcpp::Node>("umeonigiri_webnav_workers");
  auto map_listener = std::make_shared<umeonigiri_webnav::MapListener>(shared_worker_node);
  auto vision_listener = std::make_shared<umeonigiri_webnav::VisionListener>(shared_worker_node);

  umeonigiri_webnav::NavWorker nav_worker(shared_worker_node);
  umeonigiri_webnav::ArmWorker arm_worker(&nav_worker, shared_worker_node);
  arm_worker.Start();
  auto shared_cmd_vel_pub =
      shared_worker_node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  umeonigiri_webnav::CommandWorker command_worker(
      &nav_worker, &arm_worker, shared_worker_node, map_listener.get(), shared_cmd_vel_pub);
  command_worker.Start();
  umeonigiri_webnav::TeleopWorker teleop_worker(
      &nav_worker, &command_worker, shared_worker_node, std::move(shared_cmd_vel_pub));
  teleop_worker.Start();

  umeonigiri_webnav::GamepadWorkerOptions gamepad_options;
  if (const char* device = std::getenv("MEISTER_GAMEPAD_DEVICE");
      device != nullptr && device[0] != '\0') {
    gamepad_options.device = device;
  }
  umeonigiri_webnav::GamepadWorker gamepad_worker(&teleop_worker, gamepad_options,
                                                  &nav_worker, &command_worker);
  gamepad_worker.Start();
  umeonigiri_webnav::EstopWorker estop_worker(
      shared_worker_node, &nav_worker, &command_worker, &teleop_worker, &gamepad_worker);
  estop_worker.Start();
  command_worker.SetEstopSink(&estop_worker);

  umeonigiri_webnav::ModeWorker mode_worker("", shared_worker_node);
  umeonigiri_webnav::ParamWorker param_worker(shared_worker_node);

  // All callbacks on shared_worker_node are non-blocking (HTTP waits run on httplib threads);
  // SingleThreadedExecutor avoids MultiThreadedExecutor's 2-thread rcl_wait futex contention on A55 cores.
  rclcpp::executors::SingleThreadedExecutor ros_executor;
  ros_executor.add_node(shared_worker_node);
  std::thread ros_thread([&ros_executor] { ros_executor.spin(); });
  // Start NavWorker after ros_thread spins shared_worker_node so async service/action futures complete.
  nav_worker.Start();
  umeonigiri_webnav::RosbagWorker rosbag_worker(
      umeonigiri_webnav::RosbagWorker::ResolveDefaultBagRoot(*webui_dir));

  httplib::Server server;
  // cpp-httplib holds one pool thread per open keep-alive connection, and a browser
  // keeps up to 6 connections per origin open. 8 threads starved as soon as a second
  // client or an MJPEG stream was active, stalling API polls and the video stream.
  std::size_t http_threads = 32;
  if (const char* env = std::getenv("MEISTER_WEBUI_THREADS"); env != nullptr && env[0] != '\0') {
    char* end = nullptr;
    const long parsed = std::strtol(env, &end, 10);
    if (end != env && *end == '\0' && parsed >= 6 && parsed <= 64) {
      http_threads = static_cast<std::size_t>(parsed);
    }
  }
  server.new_task_queue = [http_threads] { return new httplib::ThreadPool(http_threads); };
  // 子プロセス (rosbag の ros2 bag record) に listen ソケットを継承させない。
  // 継承するとこのプロセスが死んでも 8088 が掴まれたままになり、次の起動が
  // 誰も accept しないソケットと相乗りして接続が宙吊りになる。
  // socket_t は cpp-httplib がグローバルに定義する別名 (namespace httplib の外)。
  server.set_socket_options([](socket_t sock) {
    httplib::default_socket_options(sock);
    ::fcntl(sock, F_SETFD, FD_CLOEXEC);
  });
  umeonigiri_webnav::RegisterRoutes(server, *webui_dir, *map_listener, nav_worker,
                                    *vision_listener, mode_worker, param_worker, &arm_worker,
                                    &rosbag_worker, &command_worker, &teleop_worker,
                                    &gamepad_worker, &estop_worker);

  // Wake MJPEG stream handlers before stopping httplib so listen_after_bind() returns on SIGINT.
  rclcpp::on_shutdown([vision_listener, &server] {
    vision_listener->Shutdown();
    server.stop();
  });

  const char* const bind_address = BindAddress();
  const int webui_port = ResolveWebUiPort();
  const bool bound = umeonigiri_webnav::RetryUntilSucceeds(
      [&server, bind_address, webui_port] { return server.bind_to_port(bind_address, webui_port); },
      umeonigiri_webnav::kBindRetryTimeout, umeonigiri_webnav::kBindRetryInterval,
      [] { return !rclcpp::ok(); });
  if (!bound) {
    // 原因はほぼ常に他プロセスによる 8088 の占有。ここで落ちると Web UI 無しで
    // 動き続けてしまうので、次に何を見ればよいかまで出す。
    std::cerr << "[umeonigiri_webnav] Failed to listen on " << bind_address << ":" << webui_port
              << " (" << umeonigiri_webnav::kBindRetryTimeout.count() << " ms 再試行しても空かない)"
              << std::endl
              << "  占有元の確認: ss -ltnp 'sport = :" << webui_port << "'" << std::endl
              << "  残存サーバの停止: pkill -f umeonigiri_webnav_server" << std::endl;
    teleop_worker.StopDrive();
    command_worker.SetEstopSink(nullptr);
    command_worker.Cancel();
    nav_worker.Stop();
    ros_executor.cancel();
    ros_thread.join();
    gamepad_worker.Stop();
    teleop_worker.Stop();
    estop_worker.Stop();
    command_worker.Stop();
    rosbag_worker.Stop();
    mode_worker.Stop();
    param_worker.Stop();
    arm_worker.Stop();
    rclcpp::shutdown();
    return 1;
  }
  std::cout << "[umeonigiri_webnav] Web UI ready at http://localhost:" << webui_port
            << " (bind " << bind_address << ":" << webui_port << ")" << std::endl;

  server.listen_after_bind();

  // Send zero velocity, stop NavWorker while executor is still spinning, then stop remaining workers.
  teleop_worker.StopDrive();
  command_worker.SetEstopSink(nullptr);
  command_worker.Cancel();
  nav_worker.Stop();
  ros_executor.cancel();
  ros_thread.join();
  gamepad_worker.Stop();
  teleop_worker.Stop();
  estop_worker.Stop();
  command_worker.Stop();
  rosbag_worker.Stop();
  mode_worker.Stop();
  param_worker.Stop();
  arm_worker.Stop();
  rclcpp::shutdown();
  return 0;
}
