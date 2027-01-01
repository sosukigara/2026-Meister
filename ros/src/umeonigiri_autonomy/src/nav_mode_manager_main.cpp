// SPDX-License-Identifier: MIT
/// Single-owner map->odom switcher via direct /change_state calls (avoids nav2_lifecycle_manager bond tears).
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <nav2_msgs/srv/load_map.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace {

using ChangeState = lifecycle_msgs::srv::ChangeState;
using GetState = lifecycle_msgs::srv::GetState;
using State = lifecycle_msgs::msg::State;
using Trigger = std_srvs::srv::Trigger;
using LoadMap = nav2_msgs::srv::LoadMap;
using Transition = lifecycle_msgs::msg::Transition;

enum class NavMode { kMapping, kLocalization };

constexpr auto kServiceWait = std::chrono::seconds(15);
// Short per-attempt wait + /get_state verification recovers quickly when FastDDS drops a startup response.
constexpr auto kAttemptResponseWait = std::chrono::seconds(4);
constexpr auto kGetStateWait = std::chrono::seconds(2);
constexpr int kMaxTransitionAttempts = 5;

struct LifecycleTarget {
  rclcpp::Client<ChangeState>::SharedPtr change_state;
  rclcpp::Client<GetState>::SharedPtr get_state;
};

}  // namespace

namespace umeonigiri_autonomy {

class NavModeManager : public rclcpp::Node {
 public:
  explicit NavModeManager(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("nav_mode_manager", options) {
    slam_node_ = declare_parameter<std::string>("slam_node", "/slam_toolbox");
    map_server_node_ = declare_parameter<std::string>("map_server_node", "/map_server");
    amcl_node_ = declare_parameter<std::string>("amcl_node", "/amcl");
    map_yaml_ = declare_parameter<std::string>("map_yaml", "");
    maps_dir_ = declare_parameter<std::string>("maps_dir", DefaultMapsDir());
    builtin_maps_dir_ = declare_parameter<std::string>("builtin_maps_dir", "");
    initial_mode_ = declare_parameter<std::string>("initial_mode", "mapping");
    mode_ = initial_mode_ == "localization" ? NavMode::kLocalization
                                            : NavMode::kMapping;

    // Separate callback group so service callback can await client responses.
    client_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    slam_target_ = MakeTarget(slam_node_);
    map_server_target_ = MakeTarget(map_server_node_);
    amcl_target_ = MakeTarget(amcl_node_);
    load_map_client_ = create_client<LoadMap>(map_server_node_ + "/load_map",
                                              rclcpp::ServicesQoS(), client_group_);

    mode_publisher_ = create_publisher<std_msgs::msg::String>(
        "nav_mode", rclcpp::QoS(1).transient_local().reliable());
    switch_service_ = create_service<Trigger>(
        "switch_to_localization",
        [this](const std::shared_ptr<Trigger::Request>,
               std::shared_ptr<Trigger::Response> response) {
          SwitchMode(NavMode::kLocalization, response);
        });
    // Reactivating slam_toolbox preserves its pose graph.
    mapping_service_ = create_service<Trigger>(
        "switch_to_mapping", [this](const std::shared_ptr<Trigger::Request>,
                                    std::shared_ptr<Trigger::Response> response) {
          SwitchMode(NavMode::kMapping, response);
        });
    get_service_ = create_service<Trigger>(
        "get_mode",
        [this](const std::shared_ptr<Trigger::Request>,
               std::shared_ptr<Trigger::Response> response) {
          response->success = true;
          response->message =
              mode_ == NavMode::kMapping ? "mapping" : "localization";
        });

    // Publish only after the configured owner has activated successfully.
    // Activate initial mode owner immediately once executor starts spinning;
    // wait_for_service() inside ApplyTransition blocks only until the target node appears.
    startup_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
      startup_timer_->cancel();
      std::lock_guard<std::mutex> lock(switch_mutex_);
      bool ok = false;
      if (mode_ == NavMode::kMapping) {
        ok = BringUp(slam_target_);
      } else {
        ok = BringUp(map_server_target_);
        std::string map_error;
        if (ok && !LoadLatestMap(&map_error)) {
          RCLCPP_ERROR(get_logger(), "Failed to load startup map: %s", map_error.c_str());
          ok = false;
        }
        ok = ok && BringUp(amcl_target_);
      }
      if (!ok) {
        if (mode_ == NavMode::kLocalization) {
          (void)EnsureDeactivated(map_server_target_);
          (void)EnsureDeactivated(amcl_target_);
        }
        RCLCPP_ERROR(get_logger(), "Failed to establish startup navigation mode");
      } else {
        PublishMode();
      }
    });
    RCLCPP_INFO(get_logger(), "nav_mode_manager ready (mode=%s)",
                mode_ == NavMode::kMapping ? "mapping" : "localization");
  }

 private:
  static constexpr auto kWaitSlice = std::chrono::milliseconds(250);

  template <typename ClientPtr>
  static bool WaitForServiceInterruptible(const ClientPtr& client, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      const auto slice = std::min(
          kWaitSlice, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
      if (client->wait_for_service(slice)) {
        return true;
      }
    }
    return false;
  }

  template <typename FutureT>
  static bool WaitForFutureInterruptible(FutureT& future, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok()) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      const auto slice = std::min(
          kWaitSlice, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
      if (future.wait_for(slice) == std::future_status::ready) {
        return true;
      }
    }
    return false;
  }

  LifecycleTarget MakeTarget(const std::string& node) {
    return LifecycleTarget{
        create_client<ChangeState>(node + "/change_state",
                                   rclcpp::ServicesQoS(), client_group_),
        create_client<GetState>(node + "/get_state",
                                rclcpp::ServicesQoS(), client_group_),
    };
  }

  std::optional<uint8_t> QueryState(const LifecycleTarget& target) {
    if (!WaitForServiceInterruptible(target.get_state, kGetStateWait)) {
      return std::nullopt;
    }
    auto request = std::make_shared<GetState::Request>();
    auto future = target.get_state->async_send_request(request);
    if (!WaitForFutureInterruptible(future, kGetStateWait)) {
      target.get_state->remove_pending_request(future);
      return std::nullopt;
    }
    return future.get()->current_state.id;
  }

  bool ApplyTransition(const LifecycleTarget& target, uint8_t transition,
                       uint8_t expected_state) {
    // Do not call spin_some() here; MultiThreadedExecutor already spins this node.
    if (!WaitForServiceInterruptible(target.change_state, kServiceWait)) {
      if (rclcpp::ok()) {
        RCLCPP_ERROR(get_logger(), "Service not found: %s",
                     target.change_state->get_service_name());
      }
      return false;
    }
    // Wait for /get_state too so FastDDS service discovery has settled before sending.
    WaitForServiceInterruptible(target.get_state, kGetStateWait);

    for (int attempt = 1; attempt <= kMaxTransitionAttempts && rclcpp::ok(); ++attempt) {
      if (const auto state = QueryState(target); state && *state == expected_state) {
        return true;
      }
      if (!rclcpp::ok()) {
        return false;
      }
      auto request = std::make_shared<ChangeState::Request>();
      request->transition.id = transition;
      auto future = target.change_state->async_send_request(request);
      if (WaitForFutureInterruptible(future, kAttemptResponseWait)) {
        if (future.get()->success) {
          return true;
        }
        if (const auto state = QueryState(target); state && *state == expected_state) {
          return true;
        }
        RCLCPP_ERROR(get_logger(), "%s rejected transition=%u",
                     target.change_state->get_service_name(), transition);
        return false;
      }
      target.change_state->remove_pending_request(future);
      if (!rclcpp::ok()) {
        return false;
      }
      // FastDDS can drop the reply even when the server completed the transition.
      if (const auto state = QueryState(target); state && *state == expected_state) {
        RCLCPP_INFO(get_logger(),
                    "%s timed out waiting for reply, but state=%u confirmed",
                    target.change_state->get_service_name(), expected_state);
        return true;
      }
      RCLCPP_WARN(get_logger(), "%s did not respond (attempt %d/%d)",
                  target.change_state->get_service_name(), attempt, kMaxTransitionAttempts);
    }
    if (rclcpp::ok()) {
      RCLCPP_ERROR(get_logger(), "%s did not respond",
                   target.change_state->get_service_name());
    }
    return false;
  }

  bool BringUp(const LifecycleTarget& target) {
    if (!ApplyTransition(target, Transition::TRANSITION_CONFIGURE,
                         State::PRIMARY_STATE_INACTIVE)) {
      // Allow activating only if the node was already active or inactive.
      const auto state = QueryState(target);
      if (state && *state == State::PRIMARY_STATE_ACTIVE) {
        return true;
      }
      if (!state || *state != State::PRIMARY_STATE_INACTIVE) {
        return false;
      }
    }
    return ApplyTransition(target, Transition::TRANSITION_ACTIVATE,
                           State::PRIMARY_STATE_ACTIVE);
  }

  /// Choose the most recently saved map YAML (user maps first, then read-only builtin maps).
  std::string ResolveMapYaml() const {
    std::string best = map_yaml_;
    auto best_time = std::filesystem::file_time_type::min();
    std::error_code ec;
    if (!best.empty()) {
      const auto t = std::filesystem::last_write_time(best, ec);
      if (!ec) {
        best_time = t;
      } else {
        best.clear();
      }
    }
    auto consider_dir = [&](const std::string& dir) {
      if (dir.empty()) {
        return;
      }
      std::error_code dir_ec;
      if (!std::filesystem::is_directory(dir, dir_ec) || dir_ec) {
        return;
      }
      for (const auto& entry : std::filesystem::directory_iterator(dir, dir_ec)) {
        if (dir_ec) {
          break;
        }
        std::error_code entry_ec;
        if (!entry.is_regular_file(entry_ec) || entry_ec ||
            entry.path().extension() != ".yaml") {
          continue;
        }
        const auto t = entry.last_write_time(entry_ec);
        if (entry_ec) {
          continue;
        }
        if (best.empty() || t > best_time) {
          best = entry.path().string();
          best_time = t;
        }
      }
    };
    consider_dir(maps_dir_);
    if (best.empty()) {
      consider_dir(builtin_maps_dir_);
    }
    return best;
  }

  static std::string DefaultMapsDir() {
    if (const char* override_dir = std::getenv("MEISTER_MAPS_DIR");
        override_dir != nullptr && override_dir[0] != '\0') {
      return override_dir;
    }
    if (const char* home = std::getenv("HOME"); home != nullptr && home[0] != '\0') {
      return (std::filesystem::path(home) / ".local" / "share" / "meister" / "maps").string();
    }
    return "maps";
  }

  bool LoadLatestMap(std::string* error) {
    const std::string map_yaml = ResolveMapYaml();
    if (map_yaml.empty()) {
      if (error) {
        *error = "保存済み地図 (.yaml) が見つかりません";
      }
      return false;
    }
    if (!WaitForServiceInterruptible(load_map_client_, kServiceWait)) {
      if (error) {
        *error = "map_server/load_map が見つかりません";
      }
      return false;
    }
    auto request = std::make_shared<LoadMap::Request>();
    request->map_url = map_yaml;
    auto future = load_map_client_->async_send_request(request);
    if (!WaitForFutureInterruptible(future, kAttemptResponseWait)) {
      load_map_client_->remove_pending_request(future);
      if (error) {
        *error = "map_server/load_map が応答しません";
      }
      return false;
    }
    const auto response = future.get();
    if (!response || response->result != LoadMap::Response::RESULT_SUCCESS) {
      if (error) {
        *error = "map_server/load_map failed (" +
                 std::to_string(response ? static_cast<int>(response->result) : -1) + "): " +
                 map_yaml;
      }
      return false;
    }
    RCLCPP_INFO(get_logger(), "Loaded map %s for localization", map_yaml.c_str());
    return true;
  }

  /// Deactivate current owner before activating target to prevent dual map->odom publishers.
  void SwitchMode(NavMode target,
                  const std::shared_ptr<Trigger::Response>& response) {
    std::unique_lock<std::mutex> lock(switch_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
      response->success = false;
      response->message = "モード切替中です";
      return;
    }
    if (mode_ == target) {
      response->success = false;
      response->message = "既にそのモードです";
      return;
    }

    const bool to_localization = target == NavMode::kLocalization;
    const char* const reason = to_localization
                                   ? "地図生成から保存地図ナビへ切り替えます"
                                   : "保存地図ナビから地図生成へ切り替えます（地図は引き継ぎます）";
    RCLCPP_INFO(get_logger(), "%s", reason);
    const char* const old_side = to_localization ? "地図生成側" : "自己位置推定側";
    const char* const new_side = to_localization ? "自己位置推定" : "地図生成";

    if (!DeactivateCurrent(to_localization)) {
      response->success = false;
      response->message = std::string(old_side) + "を止められませんでした";
      return;
    }
    std::string activate_error;
    if (!ActivateTarget(to_localization, &activate_error)) {
      const bool target_deactivated = DeactivateTarget(to_localization);
      bool rolled_back = false;
      if (target_deactivated) {
        rolled_back = ActivateCurrent(to_localization);
      } else {
        RCLCPP_ERROR(get_logger(),
                     "Aborting rollback: failed to deactivate target stack; refusing to run both stacks");
      }
      response->success = false;
      response->message = std::string(new_side) + "を起動できず" +
                          (activate_error.empty() ? "" : " (" + activate_error + ")") + "、" +
                          (rolled_back ? std::string(old_side) + "に戻しました"
                                       : std::string(old_side) + "にも戻せません");
      return;
    }

    mode_ = target;
    PublishMode();
    response->success = true;
    response->message = reason;
  }

  bool DeactivateCurrent(bool to_localization) {
    if (to_localization) {
      return ApplyTransition(slam_target_, Transition::TRANSITION_DEACTIVATE,
                             State::PRIMARY_STATE_INACTIVE);
    }
    // Deactivate both map_server and amcl together; roll back map_server if amcl fails.
    const bool map_ok = ApplyTransition(map_server_target_, Transition::TRANSITION_DEACTIVATE,
                                        State::PRIMARY_STATE_INACTIVE);
    if (!map_ok) {
      return false;
    }
    const bool amcl_ok = ApplyTransition(amcl_target_, Transition::TRANSITION_DEACTIVATE,
                                         State::PRIMARY_STATE_INACTIVE);
    if (!amcl_ok) {
      if (!BringUp(map_server_target_)) {
        RCLCPP_ERROR(get_logger(),
                     "Rollback failed: map_server remained INACTIVE while amcl is still ACTIVE");
      }
      return false;
    }
    return true;
  }

  bool ActivateTarget(bool to_localization, std::string* error = nullptr) {
    if (to_localization) {
      if (!BringUp(map_server_target_)) {
        if (error) {
          *error = "map_server を起動できませんでした";
        }
        return false;
      }
      if (!LoadLatestMap(error)) {
        return false;
      }
      return BringUp(amcl_target_);
    }
    return BringUp(slam_target_);
  }

  bool EnsureDeactivated(const LifecycleTarget& target) {
    const auto state = QueryState(target);
    if (state && (*state == State::PRIMARY_STATE_UNCONFIGURED ||
                  *state == State::PRIMARY_STATE_INACTIVE ||
                  *state == State::PRIMARY_STATE_FINALIZED)) {
      return true;
    }
    return ApplyTransition(target, Transition::TRANSITION_DEACTIVATE,
                           State::PRIMARY_STATE_INACTIVE);
  }

  bool DeactivateTarget(bool to_localization) {
    if (to_localization) {
      const bool map_ok = EnsureDeactivated(map_server_target_);
      const bool amcl_ok = EnsureDeactivated(amcl_target_);
      return map_ok && amcl_ok;
    }
    return EnsureDeactivated(slam_target_);
  }

  bool ActivateCurrent(bool to_localization) {
    if (to_localization) {
      return ApplyTransition(slam_target_, Transition::TRANSITION_ACTIVATE,
                             State::PRIMARY_STATE_ACTIVE);
    }
    return BringUp(map_server_target_) && BringUp(amcl_target_);
  }

  void PublishMode() {
    std_msgs::msg::String message;
    message.data = mode_ == NavMode::kMapping ? "mapping" : "localization";
    mode_publisher_->publish(message);
  }

  std::string slam_node_;
  std::string map_server_node_;
  std::string amcl_node_;
  std::string map_yaml_;
  std::string maps_dir_;
  std::string builtin_maps_dir_;
  std::string initial_mode_;
  std::mutex switch_mutex_;
  std::atomic<NavMode> mode_{NavMode::kMapping};
  rclcpp::CallbackGroup::SharedPtr client_group_;
  LifecycleTarget slam_target_;
  LifecycleTarget map_server_target_;
  LifecycleTarget amcl_target_;
  rclcpp::Client<LoadMap>::SharedPtr load_map_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_publisher_;
  rclcpp::Service<Trigger>::SharedPtr switch_service_;
  rclcpp::Service<Trigger>::SharedPtr mapping_service_;
  rclcpp::Service<Trigger>::SharedPtr get_service_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
};

}  // namespace umeonigiri_autonomy

#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_autonomy::NavModeManager)
#else
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<umeonigiri_autonomy::NavModeManager>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
#endif
