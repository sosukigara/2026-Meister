// SPDX-License-Identifier: MIT
/// Nav2 lifecycle gate: runs CONFIGURE on the lifecycle manager, waits until the
/// map->base and odom->base transforms are available, then requests RESUME.
/// With lifecycle_manager autostart disabled, this keeps costmaps from timing
/// out during startup before localization/TF is publishing.
#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <sstream>
#include <string>

#include <nav2_msgs/srv/manage_lifecycle_nodes.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace umeonigiri_autonomy {

class Nav2TfGate : public rclcpp::Node {
 public:
  explicit Nav2TfGate(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("nav2_tf_gate", options),
        buffer_(get_clock()),
        listener_(buffer_, this, false) {
    manager_service_ = declare_parameter<std::string>(
        "manager_service", "/lifecycle_manager_navigation/manage_nodes");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    poll_period_ms_ = std::max<int64_t>(5, declare_parameter<int>("poll_period_ms", 20));
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 20.0);

    client_ = create_client<ManageLifecycleNodes>(manager_service_);
    timer_ = create_wall_timer(
        std::chrono::milliseconds(poll_period_ms_), [this]() { Tick(); });
  }

 private:
  using ManageLifecycleNodes = nav2_msgs::srv::ManageLifecycleNodes;
  using ResponseFuture = std::shared_future<ManageLifecycleNodes::Response::SharedPtr>;

  enum class State {
    kWaitService,
    kWaitConfigure,
    kWaitTf,
    kWaitResume,
    kDone,
  };

  bool CanTransform(const std::string& target, const std::string& source) {
    try {
      return buffer_.canTransform(target, source, tf2::TimePointZero);
    } catch (const tf2::TransformException&) {
      return false;
    } catch (const std::exception&) {
      return false;
    }
  }

  std::string MissingTransforms(bool have_map, bool have_odom) const {
    std::ostringstream out;
    bool first = true;
    if (!have_map) {
      out << map_frame_ << "->" << base_frame_;
      first = false;
    }
    if (!have_odom) {
      if (!first) {
        out << " and ";
      }
      out << odom_frame_ << "->" << base_frame_;
    }
    return out.str();
  }

  void SendCommand(uint8_t command, State next_state) {
    auto request = std::make_shared<ManageLifecycleNodes::Request>();
    request->command = command;
    pending_future_ = client_->async_send_request(request).future.share();
    state_ = next_state;
  }

  void Finish() {
    if (timer_) {
      timer_->cancel();
    }
    state_ = State::kDone;
  }

  void Tick() {
    switch (state_) {
      case State::kWaitService: {
        if (!client_->service_is_ready()) {
          return;
        }
        RCLCPP_INFO(get_logger(),
                    "Lifecycle manager service %s is ready; requesting CONFIGURE",
                    manager_service_.c_str());
        SendCommand(ManageLifecycleNodes::Request::CONFIGURE, State::kWaitConfigure);
        break;
      }
      case State::kWaitConfigure: {
        if (!pending_future_.valid() ||
            pending_future_.wait_for(std::chrono::milliseconds(0)) !=
                std::future_status::ready) {
          return;
        }
        const auto response = pending_future_.get();
        if (!response || !response->success) {
          RCLCPP_ERROR(get_logger(), "Failed to configure Nav2 via %s",
                       manager_service_.c_str());
          Finish();
          return;
        }
        RCLCPP_INFO(get_logger(),
                    "Nav2 nodes configured; waiting for TF %s->%s and %s->%s",
                    map_frame_.c_str(), base_frame_.c_str(),
                    odom_frame_.c_str(), base_frame_.c_str());
        tf_wait_start_ = std::chrono::steady_clock::now();
        last_wait_log_ = tf_wait_start_;
        state_ = State::kWaitTf;
        break;
      }
      case State::kWaitTf: {
        const bool have_map = CanTransform(map_frame_, base_frame_);
        const bool have_odom = CanTransform(odom_frame_, base_frame_);
        const auto now_steady = std::chrono::steady_clock::now();
        const double elapsed =
            std::chrono::duration<double>(now_steady - tf_wait_start_).count();
        if (have_map && have_odom) {
          RCLCPP_INFO(get_logger(),
                      "TF ready after %.2fs (%s->%s and %s->%s); requesting RESUME",
                      elapsed, map_frame_.c_str(), base_frame_.c_str(),
                      odom_frame_.c_str(), base_frame_.c_str());
          SendCommand(ManageLifecycleNodes::Request::RESUME, State::kWaitResume);
          break;
        }
        if (tf_timeout_sec_ > 0.0 && elapsed > tf_timeout_sec_) {
          RCLCPP_WARN(get_logger(),
                      "TF still missing after %.1fs (%s); resuming Nav2 anyway so "
                      "costmap timeout remains the fallback",
                      elapsed, MissingTransforms(have_map, have_odom).c_str());
          SendCommand(ManageLifecycleNodes::Request::RESUME, State::kWaitResume);
          break;
        }
        if (std::chrono::duration<double>(now_steady - last_wait_log_).count() >= 2.0) {
          last_wait_log_ = now_steady;
          RCLCPP_INFO(get_logger(), "Waiting for TF: %s",
                      MissingTransforms(have_map, have_odom).c_str());
        }
        break;
      }
      case State::kWaitResume: {
        if (!pending_future_.valid() ||
            pending_future_.wait_for(std::chrono::milliseconds(0)) !=
                std::future_status::ready) {
          return;
        }
        const auto response = pending_future_.get();
        if (response && response->success) {
          RCLCPP_INFO(get_logger(), "Nav2 nodes are active");
        } else {
          RCLCPP_ERROR(get_logger(), "Failed to resume Nav2 via %s",
                       manager_service_.c_str());
        }
        Finish();
        break;
      }
      case State::kDone:
        break;
    }
  }

  // buffer_ MUST be declared before listener_; both are constructed before the body runs.
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;

  std::string manager_service_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  int64_t poll_period_ms_{20};
  double tf_timeout_sec_{20.0};

  rclcpp::Client<ManageLifecycleNodes>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  ResponseFuture pending_future_;
  State state_{State::kWaitService};

  std::chrono::steady_clock::time_point tf_wait_start_{};
  std::chrono::steady_clock::time_point last_wait_log_{};
};

}  // namespace umeonigiri_autonomy

#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_autonomy::Nav2TfGate)
#else
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<umeonigiri_autonomy::Nav2TfGate>());
  rclcpp::shutdown();
  return 0;
}
#endif
