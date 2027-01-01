// High-speed C++17 eye-in-hand autonomous pick-and-place orchestrator.
// Enforces strictly vertical wrist-down descent (pitch = pi, 0 deg tilt),
// parallax-free overhead optical-center IBVS visual servoing, and color-agnostic
// spatial multi-object tracking (works with YOLO or structural visual landmarks).

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <future>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "moveit_msgs/msg/display_robot_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "umeonigiri_moveit_config/arm_ik_4dof.hpp"
#include "umeonigiri_moveit_config/eye_in_hand_kinematics.hpp"
#include "umeonigiri_moveit_config/grasp_core.hpp"
#include "umeonigiri_moveit_config/map_safety.hpp"
#include "umeonigiri_moveit_config/parallax_object_detector.hpp"

namespace
{

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GripperCommand = control_msgs::action::GripperCommand;
using umeonigiri_grasp::ArmGeometry;
using umeonigiri_grasp::BasePose2D;
using umeonigiri_grasp::CameraConfig;
using umeonigiri_grasp::DetectionItem;
using umeonigiri_grasp::GraspConfig;
using umeonigiri_grasp::GraspPlan;
using umeonigiri_grasp::Joint4;
using umeonigiri_grasp::MapSafetyConfig;
using umeonigiri_grasp::OccupancyGrid2D;
using umeonigiri_grasp::JointStateInterpolator;
using umeonigiri_grasp::SpatialTargetTracker;
using umeonigiri_grasp::StabilityGate;
using umeonigiri_grasp::TargetPoseEstimator;
using umeonigiri_grasp::TrajectoryPoint4;
using umeonigiri_grasp::Vec3;

constexpr std::array<const char *, 4> kJointNames = {
  "virtual_joint1", "virtual_joint2", "virtual_joint3", "virtual_joint4"};

std::string normalize_frame_id(const std::string & f)
{
  if (!f.empty() && f.front() == '/') {
    return f.substr(1);
  }
  return f;
}

double quat_to_yaw(const geometry_msgs::msg::Quaternion & q) noexcept
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double stamp_to_sec(const builtin_interfaces::msg::Time & st) noexcept
{
  return static_cast<double>(st.sec) + static_cast<double>(st.nanosec) * 1e-9;
}

builtin_interfaces::msg::Duration sec_to_duration(double sec) noexcept
{
  builtin_interfaces::msg::Duration d;
  if (!std::isfinite(sec) || sec <= 0.0) {
    d.sec = 0;
    d.nanosec = 0;
    return d;
  }
  const double clamped = std::min(sec,
      static_cast<double>(std::numeric_limits<int32_t>::max() - 1));
  d.sec = static_cast<int32_t>(std::floor(clamped));
  d.nanosec = static_cast<uint32_t>(std::llround((clamped - static_cast<double>(d.sec)) * 1e9));
  if (d.nanosec >= 1000000000U) {
    d.sec += 1;
    d.nanosec -= 1000000000U;
  }
  return d;
}

std::string json_escape(const std::string & s)
{
  std::string out;
  out.reserve(s.size() + 8);
  for (char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) >= 0x20U) {out.push_back(c);}
        break;
    }
  }
  return out;
}

bool json_attached_true(const std::string & json_str)
{
  return json_str.find("\"attached\":true") != std::string::npos ||
         json_str.find("\"attached\": true") != std::string::npos;
}

std::string json_extract_string(const std::string & s, const std::string & key)
{
  const std::string pat = "\"" + key + "\":\"";
  auto pos = s.find(pat);
  if (pos == std::string::npos) {
    return "";
  }
  pos += pat.size();
  auto end = s.find('"', pos);
  if (end == std::string::npos) {
    return "";
  }
  return s.substr(pos, end - pos);
}

}  // namespace

namespace umeonigiri_moveit_config
{

class AutoGraspNode : public rclcpp::Node
{
public:
  explicit AutoGraspNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("auto_grasp_node", options)
  {
    cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    det_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rviz_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    auto_start_ = this->declare_parameter<bool>("auto_start", true);
    stop_on_detect_ = this->declare_parameter<bool>("stop_on_detect", true);
    init_look_floor_ = this->declare_parameter<bool>("init_look_floor", true);
    geometry_verified_ = this->declare_parameter<bool>("geometry_verified", true);
    verify_grasp_ = this->declare_parameter<bool>("verify_grasp_result", true);
    const auto det_topic = this->declare_parameter<std::string>("detection_topic", "/detections");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "virtual_arm_base_link");
    vel_scale_ = this->declare_parameter<double>("velocity_scaling", 0.85);
    acc_scale_ = this->declare_parameter<double>("acceleration_scaling", 0.85);
    lin_vel_scale_ = this->declare_parameter<double>("linear_velocity_scaling", 0.55);
    lin_acc_scale_ = this->declare_parameter<double>("linear_acceleration_scaling", 0.45);
    rviz_rate_hz_ = this->declare_parameter<double>("rviz_publish_rate_hz", 60.0);

    cam_cfg_.eye_in_hand = this->declare_parameter<bool>("eye_in_hand", true);
    cam_cfg_.width = this->declare_parameter<int>("image_width", 1920);
    cam_cfg_.height = this->declare_parameter<int>("image_height", 1080);
    cam_cfg_.hfov_rad = this->declare_parameter<double>("horizontal_fov_rad", 1.4338);
    const auto cw_xyz = this->declare_parameter<std::vector<double>>(
        "camera_wrist_xyz", {-0.062, 0.0, 0.030});
    const auto cw_rpy = this->declare_parameter<std::vector<double>>(
        "camera_wrist_rpy", {0.0, -umeonigiri_grasp::kPi * 0.5, 0.0});
    if (cw_xyz.size() >= 3) {
      cam_cfg_.wrist_xyz = {cw_xyz[0], cw_xyz[1], cw_xyz[2]};
    }
    if (cw_rpy.size() >= 3) {
      cam_cfg_.wrist_rpy = {cw_rpy[0], cw_rpy[1], cw_rpy[2]};
    }

    grasp_cfg_.grasp_plane_z = this->declare_parameter<double>("grasp_plane_z", 0.042);
    grasp_cfg_.approach_height_m = this->declare_parameter<double>("approach_height_m", 0.12);
    grasp_cfg_.inspect_height_m = this->declare_parameter<double>("inspect_height_m", 0.16);
    grasp_cfg_.fine_inspect_height_m = this->declare_parameter<double>("fine_inspect_height_m",
        0.075);
    grasp_cfg_.two_stage_ibvs = this->declare_parameter<bool>("two_stage_ibvs", true);
    grasp_cfg_.active_parallax_enabled =
      this->declare_parameter<bool>("active_parallax_enabled", false);
    grasp_cfg_.max_grasp_retries = this->declare_parameter<int>("max_grasp_retries", 1);
    grasp_cfg_.gripper_empty_threshold_m =
      this->declare_parameter<double>("gripper_empty_threshold_m", 0.004);
    grasp_cfg_.lift_height_m = this->declare_parameter<double>("lift_height_m", 0.17);
    grasp_cfg_.tip_pitch_rad =
      this->declare_parameter<double>("tip_pitch_rad", umeonigiri_grasp::kPi);
    grasp_cfg_.strict_vertical_pitch =
      this->declare_parameter<bool>("strict_vertical_pitch", false);
    grasp_cfg_.pitch_search_deg = this->declare_parameter<double>("pitch_search_deg", 0.0);
    grasp_cfg_.workspace_min_r = this->declare_parameter<double>("workspace_min_r", 0.18);
    grasp_cfg_.workspace_max_r = this->declare_parameter<double>("workspace_max_r", 0.36);
    detect_stop_max_r_ = this->declare_parameter<double>("detect_stop_max_r", 0.65);
    grasp_cfg_.visual_align_enabled = this->declare_parameter<bool>("visual_align_enabled", true);
    grasp_cfg_.align_tolerance_m = this->declare_parameter<double>("align_tolerance_m", 0.0003);
    grasp_cfg_.align_pixel_tolerance_px =
      this->declare_parameter<double>("align_pixel_tolerance_px", 1.5);
    grasp_cfg_.ibvs_gain = this->declare_parameter<double>("ibvs_gain", 0.85);
    grasp_cfg_.max_align_iters = this->declare_parameter<int>("max_align_iters", 6);
    grasp_cfg_.align_settle_sec = this->declare_parameter<double>("align_settle_sec", 0.12);
    grasp_cfg_.picked_exclusion_radius_m =
      this->declare_parameter<double>("picked_exclusion_radius_m", 0.045);
    grasp_cfg_.mission_target_count = this->declare_parameter<int>("mission_target_count", 3);
    grasp_cfg_.gripper_open_m = this->declare_parameter<double>("gripper_open_m", 0.04);
    grasp_cfg_.gripper_close_m = this->declare_parameter<double>("gripper_close_m", 0.0);

    const auto lf = this->declare_parameter<std::vector<double>>(
        "look_floor_joints", {0.0, -0.05, 1.80, 1.30});
    const auto dp = this->declare_parameter<std::vector<double>>(
        "drop_joints", {0.0, 0.2899, -2.0616, -1.3699});
    const auto st = this->declare_parameter<std::vector<double>>(
        "stow_joints", {0.0, -0.75, 1.25, 0.90});
    if (lf.size() >= 4) {
      grasp_cfg_.look_floor_joints = {lf[0], lf[1], lf[2], lf[3]};
    }
    if (dp.size() >= 4) {
      grasp_cfg_.drop_joints = {dp[0], dp[1], dp[2], dp[3]};
    }
    if (st.size() >= 4) {
      grasp_cfg_.stow_joints = {st[0], st[1], st[2], st[3]};
    }

    arm_geom_.z0 = this->declare_parameter<double>("arm_z0_m", 0.1310);
    arm_geom_.l1 = this->declare_parameter<double>("arm_l1_m", 0.2860);
    arm_geom_.l2 = this->declare_parameter<double>("arm_l2_m", 0.2805);
    arm_geom_.l3 = this->declare_parameter<double>("arm_l3_m", 0.1172);
    const auto mount_xyz = this->declare_parameter<std::vector<double>>(
        "arm_mount_xyz", {0.0419, 0.0, 0.2481});
    if (mount_xyz.size() >= 2) {
      arm_mount_x_ = mount_xyz[0];
      arm_mount_y_ = mount_xyz[1];
    }
    const auto odom_topic = this->declare_parameter<std::string>("mobile_base_odom_topic", "/odom");
    map_wall_avoidance_enabled_ =
      this->declare_parameter<bool>("map_wall_avoidance_enabled", true);
    require_map_for_base_motion_ =
      this->declare_parameter<bool>("require_map_for_base_motion", false);
    const auto map_topic = this->declare_parameter<std::string>("map_topic", "/map");
    map_frame_ = normalize_frame_id(this->declare_parameter<std::string>("map_frame", "map"));
    (void)this->declare_parameter<std::string>("odom_frame", "odom");
    robot_base_frame_ = normalize_frame_id(
        this->declare_parameter<std::string>("robot_base_frame", "base_footprint"));
    map_safety_cfg_.footprint_half_x_m =
      this->declare_parameter<double>("footprint_half_x_m", 0.394);
    map_safety_cfg_.footprint_half_y_m =
      this->declare_parameter<double>("footprint_half_y_m", 0.224);
    map_safety_cfg_.safety_margin_m =
      this->declare_parameter<double>("wall_safety_margin_m", 0.06);
    map_safety_cfg_.occupied_threshold = static_cast<int8_t>(std::clamp<int64_t>(
        this->declare_parameter<int>("map_occupied_threshold", 50), 1, 100));
    map_safety_cfg_.block_unknown =
      this->declare_parameter<bool>("map_block_unknown", false);
    map_safety_cfg_.stop_lookahead_m =
      this->declare_parameter<double>("wall_stop_lookahead_m", 0.08);
    map_safety_cfg_.stop_lookahead_rad =
      this->declare_parameter<double>("wall_stop_lookahead_rad", 0.08);

    target_classes_ = this->declare_parameter<std::vector<std::string>>(
        "target_classes",
      {"visual_object",
        "object",
        "bottle",
        "cup",
        "book",
        "cell phone",
        "remote",
        "toothbrush",
        "scissors"});
    min_conf_ = this->declare_parameter<double>("min_confidence", 0.35);
    max_width_ratio_ = this->declare_parameter<double>("max_box_width_ratio", 0.65);
    self_mask_bottom_ratio_ = std::clamp(
        this->declare_parameter<double>("self_mask_bottom_ratio", 0.30), 0.0, 0.45);
    const int confirm_frames = this->declare_parameter<int>("confirm_frames", 2);
    const double max_pixel_jump = this->declare_parameter<double>("max_pixel_jump", 35.0);
    cooldown_sec_ = this->declare_parameter<double>("cooldown_sec", 0.35);
    gate_ = StabilityGate(confirm_frames, max_pixel_jump);

    // Publishers
    state_pub_ = this->create_publisher<std_msgs::msg::String>("/auto_grasp/state", 10);
    target_pub_ = this->create_publisher<std_msgs::msg::String>("/auto_grasp/active_target", 10);
    telemetry_pub_ = this->create_publisher<std_msgs::msg::String>("/auto_grasp/telemetry", 10);
    gate_pub_ = this->create_publisher<std_msgs::msg::Bool>("/auto_grasp/geometry_verified", 10);
    {
      std_msgs::msg::Bool gate_msg;
      gate_msg.data = geometry_verified_;
      gate_pub_->publish(gate_msg);
    }
    marker_pub_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>("/auto_grasp/markers", 10);
    tcp_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/auto_grasp/tcp_path", 10);
    planned_path_pub_ =
      this->create_publisher<nav_msgs::msg::Path>("/auto_grasp/planned_path", 10);
    start_state_pub_ = this->create_publisher<moveit_msgs::msg::DisplayRobotState>(
        "/auto_grasp/start_robot_state", 10);
    goal_state_pub_ = this->create_publisher<moveit_msgs::msg::DisplayRobotState>(
        "/auto_grasp/goal_robot_state", 10);
    cmd_traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/auto_grasp/commanded_trajectory", 10);
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    nav2_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    // Software E-STOP latch: cancel every active motion goal and refuse new grasp cycles.
    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/estop", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {on_estop(msg->data);},
        rclcpp::SubscriptionOptions());

    // Action clients directly to arm & gripper controllers (fast, deterministic C++ trajectories)
    arm_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
        this, "virtual_arm_controller/follow_joint_trajectory", cb_group_);
    grip_client_ = rclcpp_action::create_client<GripperCommand>(
        this, "virtual_gripper_controller/gripper_cmd", cb_group_);

    // Subscriptions (skip high-rate sensor/detection wakeups while geometry_verified is false fail-closed).
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = cb_group_;

    if (geometry_verified_) {
      js_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
          "/joint_states",
          20,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {on_joint_states(*msg);},
          sub_opts);

      rclcpp::SubscriptionOptions det_sub_opts;
      det_sub_opts.callback_group = det_cb_group_;
      det_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
          det_topic,
          10,
        [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {on_detections(*msg);},
          det_sub_opts);

      grasp_res_sub_ = this->create_subscription<std_msgs::msg::String>(
          "/auto_grasp/grasp_result",
          10,
        [this](const std_msgs::msg::String::SharedPtr msg) {on_grasp_result(*msg);},
          sub_opts);

      odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
          odom_topic,
          20,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(*msg);},
          sub_opts);

      if (map_wall_avoidance_enabled_) {
        auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            map_topic,
            map_qos,
          [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {on_map(*msg);},
            sub_opts);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
      }
    }

    // Services
    trigger_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/auto_grasp/trigger",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {on_trigger(res);},
        rclcpp::ServicesQoS(),
        cb_group_);

    reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/auto_grasp/reset_search",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {on_reset_search(res);},
        rclcpp::ServicesQoS(),
        cb_group_);

    stop_on_detect_srv_ = this->create_service<std_srvs::srv::SetBool>(
        "/auto_grasp/set_stop_on_detect",
      [this](
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          stop_on_detect_ = req->data;
        }
        RCLCPP_INFO(
            this->get_logger(),
            "Stop-on-detect auto grasp set to %s",
            req->data ? "ON" : "OFF");
        res->success = true;
        res->message = req->data ? "stop_on_detect enabled" : "stop_on_detect disabled";
        },
        rclcpp::ServicesQoS(),
        cb_group_);

    // Manual arm control must fail closed even when RViz/telemetry are disabled.
    gate_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500),
      [this]() {
        std_msgs::msg::Bool gate_msg;
        gate_msg.data = geometry_verified_;
        gate_pub_->publish(gate_msg);
      },
        rviz_cb_group_);

    // 60 Hz RViz visualization timer (skip when geometry_verified is false fail-closed).
    if (geometry_verified_) {
      const auto rviz_period =
        std::chrono::duration<double>(1.0 / std::max(1.0, rviz_rate_hz_));
      rviz_timer_ = this->create_wall_timer(
          std::chrono::duration_cast<std::chrono::nanoseconds>(rviz_period),
        [this]() {publish_rviz_visuals();},
          rviz_cb_group_);
    }

    RCLCPP_INFO(
        this->get_logger(),
        "C++ auto_grasp_node ready (strict_vertical=%s, IBVS tol=%.2fmm/%.1fpx, color-agnostic)",
        grasp_cfg_.strict_vertical_pitch ? "true" : "false",
        grasp_cfg_.align_tolerance_m * 1000.0,
        grasp_cfg_.align_pixel_tolerance_px);

    // Defer startup scan thread to a one-shot timer so weak_from_this() is valid.
    startup_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10),
      [this]() {
        if (startup_launched_.exchange(true)) {
          return;
        }
        if (startup_timer_) {
          startup_timer_->cancel();
        }
        auto weak_self = this->weak_from_this();
        std::thread([this, weak_self]() {
          auto self = weak_self.lock();
          if (!self) {return;}
          try {
            startup_sequence();
          } catch (const std::exception & ex) {
            RCLCPP_ERROR(this->get_logger(), "Startup worker exception: %s", ex.what());
            std::lock_guard<std::mutex> lk(mtx_);
            busy_ = false;
          } catch (...) {
            RCLCPP_ERROR(this->get_logger(), "Startup worker unknown exception.");
            std::lock_guard<std::mutex> lk(mtx_);
            busy_ = false;
          }
        }).detach();
        },
        cb_group_);
  }

private:
  static double monotonic_sec() noexcept
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
           .count();
  }

  void set_state(const std::string & st)
  {
    std::string label;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      state_ = st;
      label = latest_label_;
    }
    std_msgs::msg::String msg;
    msg.data = label.empty() ? st : (st + ":" + label);
    state_pub_->publish(msg);
  }

  void startup_sequence()
  {
    set_state("INIT_SCAN");
    if (!geometry_verified_) {
      RCLCPP_WARN(
          this->get_logger(),
          "geometry_verified is false; blocking all startup arm and gripper motion.");
      {
        std::lock_guard<std::mutex> lk(mtx_);
        busy_ = false;
        latest_label_.clear();
      }
      set_state("SEARCHING");
      RCLCPP_INFO(this->get_logger(), "Ready and searching for visual landmarks (fail-closed).");
      return;
    }
    if (!arm_client_->wait_for_action_server(std::chrono::seconds(20))) {
      RCLCPP_ERROR(this->get_logger(), "Arm trajectory action server unavailable on startup.");
      {
        std::lock_guard<std::mutex> lk(mtx_);
        busy_ = false;
      }
      set_state("ERROR");
      return;
    }
    const double t0 = monotonic_sec();
    while (rclcpp::ok() && monotonic_sec() - t0 < 5.0) {
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (joints_ready_) {break;}
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    bool ready_after_wait = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      ready_after_wait = joints_ready_;
    }
    if (!ready_after_wait) {
      RCLCPP_ERROR(this->get_logger(),
          "Timed out waiting for /joint_states during startup; aborting initial motion.");
      {
        std::lock_guard<std::mutex> lk(mtx_);
        busy_ = false;
      }
      set_state("ERROR");
      return;
    }

    command_gripper(grasp_cfg_.gripper_open_m);
    if (init_look_floor_) {
      RCLCPP_INFO(this->get_logger(), "Moving to look_floor scan posture...");
      move_joint_quintic(grasp_cfg_.look_floor_joints);
    }
    {
      std::lock_guard<std::mutex> lk(mtx_);
      busy_ = false;
      latest_label_.clear();
    }
    set_state("SEARCHING");
    RCLCPP_INFO(this->get_logger(), "Ready and searching for visual landmarks.");
  }

  void on_joint_states(const sensor_msgs::msg::JointState & msg)
  {
    if (msg.name.size() < 4 || msg.position.size() < 4) {return;}
    Joint4 q{};
    uint8_t found_mask = 0;
    bool has_grip = false;
    double grip = 0.0;
    const size_t n = std::min(msg.name.size(), msg.position.size());
    for (size_t i = 0; i < n; ++i) {
      // Skip wheel/steering/suspension-only /joint_states messages before full name matching.
      if (msg.name[i].rfind("virtual_", 0) != 0) {continue;}
      if (!std::isfinite(msg.position[i])) {continue;}
      for (size_t j = 0; j < 4; ++j) {
        if (msg.name[i] == kJointNames[j]) {
          q[j] = msg.position[i];
          found_mask |= static_cast<uint8_t>(1U << j);
        }
      }
      if (msg.name[i] == "virtual_gripper_joint") {
        grip = msg.position[i];
        has_grip = true;
      }
    }
    if (found_mask != 0x0FU) {return;}

    const double ros_sec = stamp_to_sec(msg.header.stamp);
    const auto fk = umeonigiri_grasp::forward_kinematics_4dof(q, arm_geom_);
    const Vec3 tcp{fk.x, fk.y, fk.z};

    std::lock_guard<std::mutex> lk(mtx_);
    current_joints_ = q;
    if (has_grip) {
      gripper_pos_m_ = grip;
    }
    joints_ready_ = true;
    if (ros_sec > 0.0) {
      joint_interp_.push(ros_sec, q);
    }
    if (tcp_trail_.empty() ||
      std::hypot(
            tcp[0] - tcp_trail_.back()[0],
            std::hypot(tcp[1] - tcp_trail_.back()[1], tcp[2] - tcp_trail_.back()[2])) > 0.0025)
    {
      if (tcp_trail_.size() >= 350) {tcp_trail_.pop_front();}
      tcp_trail_.push_back(tcp);
    }
  }

  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) ||
      !std::isfinite(q.z) || !std::isfinite(q.w))
    {
      return;
    }
    const double yaw = quat_to_yaw(q);
    if (!std::isfinite(yaw)) {return;}
    const double vx = std::isfinite(msg.twist.twist.linear.x) ? msg.twist.twist.linear.x : 0.0;
    const double wz = std::isfinite(msg.twist.twist.angular.z) ? msg.twist.twist.angular.z : 0.0;
    std::lock_guard<std::mutex> lk(mtx_);
    odom_pose_ = BasePose2D{p.x, p.y, yaw};
    odom_vx_ = vx;
    odom_wz_ = wz;
    has_odom_ = true;
  }

  void on_map(const nav_msgs::msg::OccupancyGrid & msg)
  {
    auto grid = std::make_shared<OccupancyGrid2D>();
    grid->width = static_cast<int>(msg.info.width);
    grid->height = static_cast<int>(msg.info.height);
    grid->resolution = static_cast<double>(msg.info.resolution);
    grid->origin_x = msg.info.origin.position.x;
    grid->origin_y = msg.info.origin.position.y;
    grid->origin_yaw = quat_to_yaw(msg.info.origin.orientation);
    grid->data = msg.data;
    if (!grid->valid()) {
      return;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    map_grid_ = std::move(grid);
  }

  std::pair<std::optional<BasePose2D>, std::shared_ptr<const OccupancyGrid2D>>
  current_map_pose_and_grid()
  {
    std::shared_ptr<const OccupancyGrid2D> grid;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      grid = map_grid_;
    }
    std::optional<BasePose2D> map_pose;
    if (tf_buffer_) {
      try {
        const auto tf = tf_buffer_->lookupTransform(
            map_frame_, robot_base_frame_, tf2::TimePointZero);
        map_pose = BasePose2D{
          tf.transform.translation.x,
          tf.transform.translation.y,
          quat_to_yaw(tf.transform.rotation),
        };
      } catch (const tf2::TransformException &) {
      }
    }
    return {map_pose, grid};
  }

  void on_estop(bool engage)
  {
    estop_active_.store(engage);
    if (!engage) {
      bool resume = false;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (state_ == "ESTOP" && !busy_) {
          resume = true;
        }
      }
      if (resume) {
        set_state("SEARCHING");
      }
      return;
    }
    set_state("ESTOP");
    cancel_nav2_goals(/*wait=*/false);
    if (arm_client_) {
      arm_client_->async_cancel_all_goals();
    }
    if (grip_client_) {
      grip_client_->async_cancel_all_goals();
    }
    if (cmd_vel_pub_) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    }
  }

  void on_grasp_result(const std_msgs::msg::String & msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    last_grasp_json_ = msg.data;
    last_grasp_attached_ = json_attached_true(msg.data);
    last_grasp_stamp_ = monotonic_sec();
    const std::string model = json_extract_string(msg.data, "model");
    last_grasp_summary_ =
      last_grasp_attached_ ? ("ATTACHED:" + model) : ("MISSED:" + json_extract_string(msg.data,
        "reason"));
  }

  void on_detections(const vision_msgs::msg::Detection2DArray & msg)
  {
    if (estop_active_.load()) {
      return;
    }
    if (msg.detections.empty()) {
      bool need_recover_state = false;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (last_det_empty_ && !busy_ && state_ != "STOPPING" && !gate_dirty_) {
          return;
        }
        last_det_empty_ = true;
        latest_detections_.clear();
        latest_detected_3d_.clear();
        latest_det_stamp_ = monotonic_sec();
        latest_det_ros_sec_ = stamp_to_sec(msg.header.stamp);
        if (!busy_ && state_ != "MISSION_COMPLETE") {
          if (gate_dirty_) {
            gate_.reset();
            gate_dirty_ = false;
          }
          need_recover_state = (state_ == "STOPPING");
        }
      }
      if (need_recover_state) {
        set_state("SEARCHING");
      }
      return;
    }

    if (cam_cfg_.eye_in_hand) {
      std::lock_guard<std::mutex> lk(mtx_);
      if (!joints_ready_ && !busy_) {
        return;
      }
    }
    std::vector<DetectionItem> items;
    items.reserve(msg.detections.size());
    for (const auto & det : msg.detections) {
      if (det.results.empty()) {continue;}
      const auto & hyp = det.results[0].hypothesis;
      const double cx = det.bbox.center.position.x;
      const double cy = det.bbox.center.position.y;
      const double sx = det.bbox.size_x;
      const double sy = det.bbox.size_y;
      if (!std::isfinite(hyp.score) || !std::isfinite(cx) || !std::isfinite(cy) ||
        !std::isfinite(sx) || !std::isfinite(sy) || sx <= 0.0 || sy <= 0.0)
      {
        continue;
      }
      const double theta = std::isfinite(det.bbox.center.theta) ? det.bbox.center.theta : 0.0;
      items.push_back(DetectionItem{
          det.id.empty() ? hyp.class_id : det.id,
          hyp.class_id,
          hyp.score,
          cx,
          cy,
          sx,
          sy,
          theta,
      });
    }

    const double det_ros_sec = stamp_to_sec(msg.header.stamp);
    Joint4 joints{};
    bool stationary = false;
    bool joints_ready = false;
    bool busy = true;
    bool stop_detect_snapshot = true;
    std::string state_copy;
    std::vector<Vec3> picked_pos_copy;
    std::vector<Vec3> failed_pos_copy;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      const double now_mono = monotonic_sec();
      last_det_empty_ = false;
      latest_detections_ = items;
      latest_det_stamp_ = now_mono;
      latest_det_ros_sec_ = det_ros_sec;
      joints = joint_interp_.lookup(det_ros_sec, current_joints_);
      stationary = joint_interp_.is_stationary(0.05, 0.005);
      joints_ready = joints_ready_;
      busy = busy_;
      stop_detect_snapshot = stop_on_detect_;
      state_copy = state_;
      picked_pos_copy = picked_positions_;
      failed_positions_.erase(
          std::remove_if(
              failed_positions_.begin(), failed_positions_.end(),
          [now_mono](const FailedPosition & fp) {return now_mono >= fp.expires_at_s;}),
          failed_positions_.end());
      failed_pos_copy.reserve(failed_positions_.size());
      for (const auto & fp : failed_positions_) {
        failed_pos_copy.push_back(fp.xyz);
      }
    }

    if (cam_cfg_.eye_in_hand && !joints_ready) {return;}

    struct Det3D
    {
      std::string track_key;
      std::string label;
      double score;
      Vec3 xyz;
      bool active;
      DetectionItem item;
    };
    std::vector<Det3D> det_3d;
    det_3d.reserve(items.size());

    for (const auto & item : items) {
      if (!umeonigiri_grasp::is_class_allowed(item, target_classes_)) {continue;}
      if (item.score < min_conf_) {continue;}
      if (cam_cfg_.width > 0 &&
        (item.width / static_cast<double>(cam_cfg_.width)) > max_width_ratio_)
      {
        continue;
      }
      if (cam_cfg_.height > 0 && self_mask_bottom_ratio_ > 0.0) {
        const double valid_h = static_cast<double>(cam_cfg_.height) *
          (1.0 - self_mask_bottom_ratio_);
        if (item.cy >= valid_h) {
          continue;
        }
      }

      const double gz_z =
        umeonigiri_grasp::resolve_target_grasp_z(item.label, grasp_cfg_.grasp_plane_z);
      const double proj_max_r =
        (stop_detect_snapshot && !busy) ?
        std::max(grasp_cfg_.workspace_max_r, detect_stop_max_r_) :
        grasp_cfg_.workspace_max_r;
      auto proj = umeonigiri_grasp::project_detection_with_weight(
          item,
          cam_cfg_,
          gz_z,
          joints,
          arm_geom_,
          grasp_cfg_.workspace_min_r,
          proj_max_r);
      if (!proj.has_value()) {continue;}

      const bool already_picked =
        umeonigiri_grasp::is_position_excluded(
              proj->xyz, picked_pos_copy, grasp_cfg_.picked_exclusion_radius_m) ||
        umeonigiri_grasp::is_position_excluded(
              proj->xyz, failed_pos_copy, grasp_cfg_.picked_exclusion_radius_m);
      if (!already_picked && !busy && stationary) {
        std::pair<std::string, Vec3> updated;
        {
          std::lock_guard<std::mutex> lk(mtx_);
          updated = spatial_tracker_.update_observation(item.label, proj->xyz, proj->weight);
        }
        DetectionItem tracked_item = item;
        tracked_item.label = updated.first;
        det_3d.push_back(
            Det3D{updated.first, item.label, item.score, updated.second, true,
            std::move(tracked_item)});
      } else {
        det_3d.push_back(
            Det3D{item.label, item.label, item.score, proj->xyz, !already_picked, item});
      }
    }

    {
      std::lock_guard<std::mutex> lk(mtx_);
      latest_detected_3d_.clear();
      for (const auto & d : det_3d) {
        latest_detected_3d_.push_back({d.track_key, d.score, d.xyz, d.active});
      }
    }

    if (busy || state_copy == "MISSION_COMPLETE") {return;}

    // Select highest-scoring active visual landmark inside strict vertical workspace.
    const Det3D * best = nullptr;
    for (const auto & d : det_3d) {
      if (!d.active) {continue;}
      if (best == nullptr || d.score > best->score) {
        best = &d;
      }
    }
    if (best == nullptr) {
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (gate_dirty_) {
          gate_.reset();
          gate_dirty_ = false;
        }
      }
      if (state_copy == "STOPPING") {
        set_state("SEARCHING");
      }
      return;
    }

    std::pair<bool, int> gate_res{false, 0};
    bool stop_detect_enabled = true;
    bool has_odom_now = false;
    BasePose2D odom_at_det{};
    {
      std::lock_guard<std::mutex> lk(mtx_);
      latest_target_xyz_ = best->xyz;
      latest_label_ = best->label;
      gate_res = gate_.update(best->item);
      gate_dirty_ = true;
      stop_detect_enabled = stop_on_detect_;
      has_odom_now = has_odom_;
      odom_at_det = odom_pose_;
    }
    const auto [locked, streak] = gate_res;
    if (!auto_start_) {return;}
    if (monotonic_sec() - last_cycle_end_.load() < cooldown_sec_) {return;}

    // Require confirm_frames stability before canceling Nav2 or starting a grasp cycle;
    // canceling on a single-frame false positive would silently halt navigation without grasping.
    if (!locked || !geometry_verified_) {return;}

    // Pass the upper quarter of the oblique bounding box so ray intersection estimates the
    // physical top of the object (z_top) without over-biasing toward the far edge.
    const double scan_top_v = std::max(0.0, best->item.cy - 0.42 * best->item.height);
    if (stop_detect_enabled && streak >= 1) {
      const double dist_m = std::hypot(best->xyz[0], best->xyz[1]);
      RCLCPP_INFO(
          this->get_logger(),
          "Stop-on-detect confirmed: canceling Nav2 goals "
          "(label=%s, xyz=[%.3f, %.3f, %.3f]m, dist=%.3fm, score=%.2f, streak=%d)",
          best->label.c_str(),
          best->xyz[0],
          best->xyz[1],
          best->xyz[2],
          dist_m,
          best->score,
          streak);
      cancel_nav2_goals(/*wait=*/false);
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      if (state_copy != "STOPPING") {
        set_state("STOPPING");
      }
    }

    if (!start_grasp_async(
            best->xyz, best->label, best->item.cx, scan_top_v, joints,
            has_odom_now ? std::optional<BasePose2D>(odom_at_det) : std::nullopt,
            best->item.theta))
    {
      if (stop_detect_enabled) {
        set_state("SEARCHING");
      }
    }
  }

  void on_trigger(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (estop_active_.load()) {
      res->success = false;
      res->message = "E-STOP active.";
      return;
    }
    std::optional<Vec3> tgt;
    std::string lbl;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      tgt = latest_target_xyz_;
      lbl = latest_label_;
    }
    if (!tgt.has_value() ||
      !std::isfinite((*tgt)[0]) || !std::isfinite((*tgt)[1]) || !std::isfinite((*tgt)[2]))
    {
      res->success = false;
      res->message = "No valid visual landmark localized yet.";
      return;
    }
    const bool started = start_grasp_async(*tgt, lbl, -1.0, -1.0, std::nullopt);
    res->success = started;
    res->message = started ? "Grasp cycle started." : "Arm is busy.";
  }

  void on_reset_search(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (!geometry_verified_) {
      res->success = false;
      res->message = "Geometry unverified.";
      return;
    }
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (busy_) {
        res->success = false;
        res->message = "Arm is busy.";
        return;
      }
      busy_ = true;
      picked_models_.clear();
      picked_positions_.clear();
      failed_positions_.clear();
      tcp_trail_.clear();
      planned_waypoints_.clear();
      planned_tcp_pts_.clear();
      spatial_tracker_.clear();
      gate_.reset();
      gate_dirty_ = false;
      last_grasp_summary_ = "RESET";
    }
    set_state("RETURN_SCAN");
    auto weak_self = this->weak_from_this();
    std::thread([this, weak_self]() {
        auto self = weak_self.lock();
        if (!self) {return;}
        struct BusyResetGuard
        {
          AutoGraspNode * node;
          ~BusyResetGuard()
          {
            std::lock_guard<std::mutex> lk(node->mtx_);
            node->busy_ = false;
          }
        } guard{this};
        try {
          move_joint_quintic(grasp_cfg_.look_floor_joints);
          if (rclcpp::ok()) {
            set_state("SEARCHING");
          }
        } catch (const std::exception & ex) {
          RCLCPP_ERROR(this->get_logger(), "Reset search worker exception: %s", ex.what());
        } catch (...) {
          RCLCPP_ERROR(this->get_logger(), "Reset search worker unknown exception.");
        }
    }).detach();
    res->success = true;
    res->message = "Mission reset; moving to look_floor posture.";
  }

  bool start_grasp_async(
    const Vec3 & target_xyz,
    const std::string & label,
    double scan_u = -1.0,
    double scan_v = -1.0,
    const std::optional<Joint4> & scan_joints = std::nullopt,
    const std::optional<BasePose2D> & odom_at_det = std::nullopt,
    double target_theta = 0.0)
  {
    if (!geometry_verified_ || estop_active_.load()) {return false;}
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (busy_) {return false;}
      busy_ = true;
    }
    auto weak_self = this->weak_from_this();
    std::thread([this, weak_self, target_xyz, label, scan_u, scan_v, scan_joints, odom_at_det,
      target_theta]() {
        auto self = weak_self.lock();
        if (!self) {return;}
        struct BusyResetGuard
        {
          AutoGraspNode * node;
          ~BusyResetGuard()
          {
            std::lock_guard<std::mutex> lk(node->mtx_);
            node->busy_ = false;
          }
        } guard{this};
        try {
          execute_pick_and_place(
              target_xyz, label, scan_u, scan_v, scan_joints, odom_at_det, target_theta);
        } catch (const std::exception & ex) {
          RCLCPP_ERROR(this->get_logger(), "Grasp worker exception: %s", ex.what());
        } catch (...) {
          RCLCPP_ERROR(this->get_logger(), "Grasp worker unknown exception.");
        }
      }).detach();
    return true;
  }

  // Continuously publish zero cmd_vel until the mobile base settles to rest so Nav2 or
  // momentum does not carry the object out of the eye-in-hand camera FOV before pre-grasp.
  void cancel_nav2_goals(bool wait = true)
  {
    // Abort any active Nav2 NavigateToPose goal so controller_server stops fighting /cmd_vel.
    if (nav2_client_ && nav2_client_->action_server_is_ready()) {
      auto fut = nav2_client_->async_cancel_all_goals();
      if (wait && fut.valid()) {
        fut.wait_for(std::chrono::milliseconds(400));
      }
    }
  }

  void brake_and_settle_base(double timeout_sec = 0.80)
  {
    cancel_nav2_goals();
    const double start_t = monotonic_sec();
    const double deadline = start_t + timeout_sec;
    // Wait past Nav2 velocity_smoother's velocity_timeout (0.25 s) so stale zero-twist
    // publishes from Nav2 do not fight subsequent /cmd_vel commands during BASE_ALIGN.
    const double min_wait_s = (timeout_sec >= 0.35) ? 0.30 : 0.0;
    int still_ticks = 0;
    while (rclcpp::ok() && monotonic_sec() < deadline) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      bool has_odom = false;
      double vx = 0.0;
      double wz = 0.0;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        has_odom = has_odom_;
        vx = odom_vx_;
        wz = odom_wz_;
      }
      const bool past_min_wait = (monotonic_sec() >= start_t + min_wait_s);
      if (!has_odom) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        if (++still_ticks >= 4 && past_min_wait) {break;}
        continue;
      }
      if (std::abs(vx) < 0.015 && std::abs(wz) < 0.03) {
        if (++still_ticks >= 3 && past_min_wait) {break;}
      } else {
        still_ticks = 0;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
  }

  static double wrap_angle(double a) noexcept
  {
    return std::remainder(a, 2.0 * umeonigiri_grasp::kPi);
  }

  // Rotate the mobile base in place by signed_angle_rad (+CCW) using odometry feedback,
  // clamped and guarded in real time against /map walls using live map->base_footprint TF.
  bool rotate_base_by(double signed_angle_rad, double max_wz = 1.05)
  {
    if (std::abs(signed_angle_rad) <= 0.025) {return false;}

    if (map_wall_avoidance_enabled_) {
      const auto [map_pose, grid] = current_map_pose_and_grid();
      if (!map_pose.has_value() || !grid) {
        if (require_map_for_base_motion_) {
          RCLCPP_WARN(
              this->get_logger(),
              "Blocking base rotation (%+.1f deg): map or map->%s localization unavailable.",
              signed_angle_rad * (180.0 / umeonigiri_grasp::kPi),
              robot_base_frame_.c_str());
          return false;
        }
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Map/TF unavailable during base rotation; falling back to odometry-only.");
      } else {
        const auto safe = umeonigiri_grasp::compute_safe_rotation(
            *grid, *map_pose, signed_angle_rad, map_safety_cfg_);
        if (safe.clamped) {
          RCLCPP_WARN(
              this->get_logger(),
              "Wall-avoidance clamped rotation %+.1f deg -> %+.1f deg.",
              signed_angle_rad * (180.0 / umeonigiri_grasp::kPi),
              safe.value * (180.0 / umeonigiri_grasp::kPi));
          signed_angle_rad = safe.value;
        }
        if (std::abs(signed_angle_rad) <= 0.025) {
          return false;
        }
      }
    }

    const double abs_target = std::abs(signed_angle_rad);
    BasePose2D start_pose{};
    bool has_odom = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      start_pose = odom_pose_;
      has_odom = has_odom_;
    }
    const double goal_yaw = wrap_angle(start_pose.yaw + signed_angle_rad);
    const double open_loop_dur = abs_target / std::max(0.15, std::abs(max_wz));
    const double max_dur = std::min(5.0, has_odom ? (open_loop_dur + 1.0) : open_loop_dur);
    const double deadline = monotonic_sec() + max_dur;
    bool moved = false;
    while (rclcpp::ok() && monotonic_sec() < deadline) {
      if (estop_active_.load()) {
        RCLCPP_WARN(this->get_logger(), "E-STOP active; aborting in-place rotation.");
        break;
      }
      double err = signed_angle_rad;
      if (has_odom) {
        BasePose2D cur{};
        {
          std::lock_guard<std::mutex> lk(mtx_);
          cur = odom_pose_;
        }
        err = wrap_angle(goal_yaw - cur.yaw);
        if (std::abs(err) <= 0.025) {break;}
      }
      geometry_msgs::msg::Twist cmd;
      const double wz_mag = std::clamp(std::abs(err) * 2.4, 0.28, std::abs(max_wz));
      cmd.angular.z = std::copysign(wz_mag, err);

      if (map_wall_avoidance_enabled_) {
        const auto [live_pose, live_grid] = current_map_pose_and_grid();
        if (!live_pose.has_value() || !live_grid) {
          if (require_map_for_base_motion_) {
            RCLCPP_WARN(
                this->get_logger(),
                "Wall-avoidance guard halted in-place rotation: map/TF lost mid-motion.");
            break;
          }
        } else if (!umeonigiri_grasp::is_live_motion_safe(
                       *live_grid, *live_pose, 0.0, cmd.angular.z, map_safety_cfg_))
        {
          RCLCPP_WARN(
              this->get_logger(),
              "Wall-avoidance real-time guard halted in-place rotation near obstacle.");
          break;
        }
      }

      cmd_vel_pub_->publish(cmd);
      moved = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    brake_and_settle_base(0.45);
    return moved;
  }

  // Slowly shift the mobile base forward (+distance_m) or reverse (-distance_m) using
  // odometry feedback, clamped and guarded in real time against /map walls.
  bool shift_base_by(double signed_distance_m, double speed_mps = 0.12)
  {
    if (std::abs(signed_distance_m) <= 0.01) {return false;}

    if (map_wall_avoidance_enabled_) {
      const auto [map_pose, grid] = current_map_pose_and_grid();
      if (!map_pose.has_value() || !grid) {
        if (require_map_for_base_motion_) {
          RCLCPP_WARN(
              this->get_logger(),
              "Blocking base shift (%+.3f m): map or map->%s localization unavailable.",
              signed_distance_m,
              robot_base_frame_.c_str());
          return false;
        }
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Map/TF unavailable during base shift; falling back to odometry-only.");
      } else {
        const auto safe = umeonigiri_grasp::compute_safe_shift(
            *grid, *map_pose, signed_distance_m, map_safety_cfg_);
        if (safe.clamped) {
          RCLCPP_WARN(
              this->get_logger(),
              "Wall-avoidance clamped base shift %+.3f m -> %+.3f m.",
              signed_distance_m, safe.value);
          signed_distance_m = safe.value;
        }
        if (std::abs(signed_distance_m) <= 0.01) {
          return false;
        }
      }
    }

    const double distance_m = std::abs(signed_distance_m);
    BasePose2D start_pose{};
    bool has_odom = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      start_pose = odom_pose_;
      has_odom = has_odom_;
    }
    const double open_loop_dur = distance_m / std::max(0.05, std::abs(speed_mps));
    const double max_dur = std::min(4.0, has_odom ? (open_loop_dur + 0.6) : open_loop_dur);
    const double deadline = monotonic_sec() + max_dur;
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = (signed_distance_m >= 0.0) ? std::abs(speed_mps) : -std::abs(speed_mps);
    bool moved = false;
    while (rclcpp::ok() && monotonic_sec() < deadline) {
      if (estop_active_.load()) {
        RCLCPP_WARN(this->get_logger(), "E-STOP active; aborting base shift.");
        break;
      }
      if (has_odom) {
        BasePose2D cur{};
        {
          std::lock_guard<std::mutex> lk(mtx_);
          cur = odom_pose_;
        }
        const double traveled = std::hypot(cur.x - start_pose.x, cur.y - start_pose.y);
        if (traveled >= distance_m) {break;}
      }

      if (map_wall_avoidance_enabled_) {
        const auto [live_pose, live_grid] = current_map_pose_and_grid();
        if (!live_pose.has_value() || !live_grid) {
          if (require_map_for_base_motion_) {
            RCLCPP_WARN(
                this->get_logger(),
                "Wall-avoidance guard halted base shift: map/TF lost mid-motion.");
            break;
          }
        } else if (!umeonigiri_grasp::is_live_motion_safe(
                       *live_grid, *live_pose, cmd.linear.x, 0.0, map_safety_cfg_))
        {
          RCLCPP_WARN(
              this->get_logger(),
              "Wall-avoidance real-time guard halted base shift near obstacle.");
          break;
        }
      }

      cmd_vel_pub_->publish(cmd);
      moved = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    brake_and_settle_base(0.50);
    return moved;
  }

  // Wait briefly for a fresh stationary detection after braking/reversing to refresh target_xyz.
  std::optional<std::tuple<Vec3, double, double, Joint4, double>> reacquire_stationary_target(
    const Vec3 & hint_xyz,
    double wait_sec = 0.35)
  {
    const double after_t = monotonic_sec();
    const double deadline = after_t + wait_sec;
    while (rclcpp::ok() && monotonic_sec() < deadline) {
      std::vector<DetectionItem> items;
      double det_stamp = 0.0;
      double det_ros = 0.0;
      Joint4 joints{};
      {
        std::lock_guard<std::mutex> lk(mtx_);
        items = latest_detections_;
        det_stamp = latest_det_stamp_;
        det_ros = latest_det_ros_sec_;
        joints = joint_interp_.lookup(det_ros, current_joints_);
      }
      if (det_stamp > after_t && !items.empty()) {
        const DetectionItem * best_item = nullptr;
        Vec3 best_xyz{};
        double best_dist = std::numeric_limits<double>::infinity();
        for (const auto & item : items) {
          if (!umeonigiri_grasp::is_class_allowed(item, target_classes_)) {continue;}
          if (item.score < min_conf_) {continue;}
          if (cam_cfg_.width > 0 &&
            (item.width / static_cast<double>(cam_cfg_.width)) > max_width_ratio_)
          {
            continue;
          }
          if (cam_cfg_.height > 0 && self_mask_bottom_ratio_ > 0.0) {
            const double valid_h = static_cast<double>(cam_cfg_.height) *
              (1.0 - self_mask_bottom_ratio_);
            if (item.cy >= valid_h) {continue;}
          }
          const double gz_z =
            umeonigiri_grasp::resolve_target_grasp_z(item.label, grasp_cfg_.grasp_plane_z);
          const double search_max_r =
            std::max(grasp_cfg_.workspace_max_r, detect_stop_max_r_);
          auto proj = umeonigiri_grasp::project_detection_with_weight(
              item, cam_cfg_, gz_z, joints, arm_geom_,
              0.08, search_max_r);
          if (!proj.has_value()) {continue;}
          const double d = std::hypot(proj->xyz[0] - hint_xyz[0], proj->xyz[1] - hint_xyz[1]);
          if (d < best_dist) {
            best_dist = d;
            best_xyz = proj->xyz;
            best_item = &item;
          }
        }
        if (best_item != nullptr) {
          const double top_v = std::max(0.0, best_item->cy - 0.42 * best_item->height);
          return std::make_tuple(best_xyz, best_item->cx, top_v, joints, best_item->theta);
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    return std::nullopt;
  }

  void publish_endpoint_states(const Joint4 & start_q, const Joint4 & goal_q)
  {
    double grip_pos = 0.04;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      grip_pos = gripper_pos_m_;
    }
    auto make_msg = [this, grip_pos](const Joint4 & q) {
        moveit_msgs::msg::DisplayRobotState msg;
        msg.state.joint_state.header.stamp = this->get_clock()->now();
        msg.state.joint_state.name = {
          "virtual_joint1",
          "virtual_joint2",
          "virtual_joint3",
          "virtual_joint4",
          "virtual_gripper_joint"};
        msg.state.joint_state.position = {q[0], q[1], q[2], q[3], grip_pos};
        return msg;
      };
    start_state_pub_->publish(make_msg(start_q));
    goal_state_pub_->publish(make_msg(goal_q));
  }

  bool send_trajectory(const std::vector<TrajectoryPoint4> & traj)
  {
    if (traj.empty() || estop_active_.load()) {return false;}
    if (!arm_client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(this->get_logger(), "Arm FollowJointTrajectory server unavailable.");
      return false;
    }

    publish_endpoint_states(traj.front().positions, traj.back().positions);

    std::string phase_tag;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      phase_tag = state_;
    }
    FollowJointTrajectory::Goal goal;
    goal.trajectory.header.frame_id = phase_tag;
    goal.trajectory.joint_names.assign(kJointNames.begin(), kJointNames.end());
    goal.trajectory.points.reserve(traj.size());
    for (const auto & pt : traj) {
      trajectory_msgs::msg::JointTrajectoryPoint jpt;
      jpt.time_from_start = sec_to_duration(pt.time_sec);
      jpt.positions.assign(pt.positions.begin(), pt.positions.end());
      jpt.velocities.assign(pt.velocities.begin(), pt.velocities.end());
      jpt.accelerations.assign(pt.accelerations.begin(), pt.accelerations.end());
      goal.trajectory.points.push_back(std::move(jpt));
    }
    cmd_traj_pub_->publish(goal.trajectory);

    auto gh_future = arm_client_->async_send_goal(goal);
    if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      return false;
    }
    auto gh = gh_future.get();
    if (!gh) {
      return false;
    }

    auto res_future = arm_client_->async_get_result(gh);
    if (res_future.wait_for(std::chrono::seconds(15)) != std::future_status::ready) {
      RCLCPP_WARN(this->get_logger(), "Arm trajectory timed out; canceling active goal.");
      auto cancel_future = arm_client_->async_cancel_goal(gh);
      cancel_future.wait_for(std::chrono::seconds(2));
      return false;
    }
    auto wrapped = res_future.get();
    return wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
           wrapped.result &&
           wrapped.result->error_code == FollowJointTrajectory::Result::SUCCESSFUL;
  }

  bool move_joint_quintic(const Joint4 & goal_q, bool slow = false)
  {
    Joint4 start_q{};
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (!joints_ready_) {
        RCLCPP_ERROR(this->get_logger(),
            "Refusing move_joint_quintic before /joint_states received.");
        return false;
      }
      start_q = current_joints_;
    }
    const auto traj = umeonigiri_grasp::build_quintic_joint_trajectory(
        start_q,
        goal_q,
        arm_geom_,
        slow ? lin_vel_scale_ : vel_scale_,
        slow ? lin_acc_scale_ : acc_scale_,
        0.14,
        32);
    return send_trajectory(traj);
  }

  bool move_cartesian_linear(
    const Vec3 & goal_xyz,
    double goal_pitch,
    const Joint4 & fallback_q,
    bool strict_vertical = true,
    double max_cart_vel = 0.28)
  {
    Joint4 start_q{};
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (!joints_ready_) {
        RCLCPP_ERROR(this->get_logger(),
            "Refusing move_cartesian_linear before /joint_states received.");
        return false;
      }
      start_q = current_joints_;
    }
    auto traj = umeonigiri_grasp::build_cartesian_linear_trajectory(
        start_q,
        goal_xyz,
        arm_geom_,
        max_cart_vel,
        lin_vel_scale_,
        lin_acc_scale_,
        0.14,
        48,
        true,
        goal_pitch,
        strict_vertical,
        grasp_cfg_.pitch_search_deg);
    if (traj.has_value()) {
      return send_trajectory(*traj);
    }
    if (strict_vertical) {
      RCLCPP_ERROR(
          this->get_logger(),
          "Strict vertical Cartesian-LIN infeasible for (%.3f, %.3f, %.3f); aborting without wrist tilt.",
          goal_xyz[0],
          goal_xyz[1],
          goal_xyz[2]);
      return false;
    }
    RCLCPP_WARN(this->get_logger(), "Cartesian-LIN IK infeasible; using quintic joint fallback.");
    return move_joint_quintic(fallback_q, true);
  }

  bool command_gripper(double position_m)
  {
    if (estop_active_.load()) {return false;}
    if (!grip_client_->wait_for_action_server(std::chrono::seconds(3))) {
      RCLCPP_WARN(this->get_logger(), "Gripper action server unavailable.");
      return false;
    }
    GripperCommand::Goal goal;
    goal.command.position = position_m;
    goal.command.max_effort = 20.0;

    auto gh_future = grip_client_->async_send_goal(goal);
    if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      return false;
    }
    auto gh = gh_future.get();
    if (!gh) {return false;}

    auto res_future = grip_client_->async_get_result(gh);
    if (res_future.wait_for(std::chrono::seconds(8)) != std::future_status::ready) {
      RCLCPP_WARN(this->get_logger(), "Gripper action timed out; canceling active goal.");
      auto cancel_future = grip_client_->async_cancel_goal(gh);
      cancel_future.wait_for(std::chrono::seconds(2));
      return false;
    }
    auto wrapped = res_future.get();
    return wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
           wrapped.result && wrapped.result->reached_goal;
  }

  void update_planned_visuals(const GraspPlan & plan)
  {
    const auto drop_fk = umeonigiri_grasp::forward_kinematics_4dof(plan.drop_joints, arm_geom_);
    const Vec3 drop_xyz{drop_fk.x, drop_fk.y, drop_fk.z};
    Joint4 start_q{};
    {
      std::lock_guard<std::mutex> lk(mtx_);
      start_q = current_joints_;
      planned_waypoints_ = {
        {"1:PRE", plan.pre_grasp_xyz},
        {"2:GRASP", plan.target_xyz},
        {"3:LIFT", plan.lift_xyz},
        {"4:DROP", drop_xyz},
      };
      planned_tcp_pts_.clear();
      const std::array<Joint4, 5> seq = {
        start_q, plan.pre_grasp_joints, plan.grasp_joints, plan.lift_joints, plan.drop_joints};
      for (size_t seg = 0; seg + 1 < seq.size(); ++seg) {
        for (int k = 0; k < 10; ++k) {
          const double a = static_cast<double>(k) / 10.0;
          Joint4 q{};
          for (int j = 0; j < 4; ++j) {
            q[j] = seq[seg][j] + a * (seq[seg + 1][j] - seq[seg][j]);
          }
          const auto fk = umeonigiri_grasp::forward_kinematics_4dof(q, arm_geom_);
          planned_tcp_pts_.push_back(Vec3{fk.x, fk.y, fk.z});
        }
      }
      planned_tcp_pts_.push_back(drop_xyz);
    }
    publish_endpoint_states(start_q, plan.grasp_joints);
  }

  // Parallax-free overhead IBVS visual servoing: drives the recognized visual landmark
  // directly onto the camera optical center (cx, cy) while keeping wrist pitch = pi.
  // At (du, dv) = (0, 0), target XY equals the settled camera nadir XY regardless of height.
  // When an oblique scan ray is available, intersects it with the locked XY column to
  // estimate object grasp Z automatically (prevents wrist collision on tall objects and
  // eliminates fixed-plane Z error).
  struct RefineResult
  {
    Vec3 xyz{};
    bool visual_seen = false;
    bool converged = false;
    double xy_err_m = 1.0;
    double px_err = 999.0;
  };

  RefineResult refine_target_eye_in_hand(
    const Vec3 & current_target,
    const std::string & label,
    double scan_u = -1.0,
    double scan_v = -1.0,
    const std::optional<Joint4> & scan_joints = std::nullopt)
  {
    RefineResult res{};
    res.xyz = current_target;
    if (!cam_cfg_.eye_in_hand || !grasp_cfg_.visual_align_enabled) {
      res.visual_seen = true;
      res.converged = true;
      res.xy_err_m = 0.0;
      res.px_err = 0.0;
      return res;
    }
    Vec3 refined = current_target;
    const double obj_z = current_target[2];
    const auto intr = cam_cfg_.to_intrinsics();
    bool ibvs_updated = false;

    for (int iter = 0; iter < grasp_cfg_.max_align_iters; ++iter) {
      std::this_thread::sleep_for(
          std::chrono::duration<double>(grasp_cfg_.align_settle_sec));

      // Collect fresh stationary overhead frames and Huber-fuse sub-pixel landmark (u, v).
      TargetPoseEstimator uv_est(8, 0.75, 40.0);
      int clean_hits = 0;
      double last_used_ros = -1.0;
      Joint4 settled_q{};
      const double deadline = monotonic_sec() + 1.20;
      while (clean_hits < 3 && monotonic_sec() < deadline && rclcpp::ok()) {
        std::vector<DetectionItem> items;
        double stamp = 0.0;
        double det_ros = 0.0;
        Joint4 joints{};
        bool stationary = true;
        {
          std::lock_guard<std::mutex> lk(mtx_);
          items = latest_detections_;
          stamp = latest_det_stamp_;
          det_ros = latest_det_ros_sec_;
          joints = joint_interp_.lookup(det_ros, current_joints_);
          stationary = joint_interp_.is_stationary(0.03, 0.004);
        }
        // Wait for a fresh frame after state-gated PRE_GRASP instead of aborting IBVS immediately.
        if (monotonic_sec() - stamp > 0.8) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        if (!stationary) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        if (det_ros > 0.0 && det_ros <= last_used_ros) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        last_used_ros = det_ros;

        // Use wider association gate on iter 0 to absorb initial oblique parallax + brake shift.
        const double assoc_gate_m = (iter == 0) ? 0.13 : 0.085;
        auto cand = umeonigiri_grasp::select_nearest_visual_landmark(
            items,
            target_classes_,
            min_conf_,
            max_width_ratio_,
            cam_cfg_,
            joints,
            refined,
            arm_geom_,
            assoc_gate_m);
        if (!cand.has_value()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        const double w = umeonigiri_grasp::detection_quality_weight(
            cand->cx, cand->cy, cand->width, cand->height, cand->score,
            cam_cfg_.width, cam_cfg_.height);
        uv_est.add_observation(label, Vec3{cand->cx, cand->cy, 0.0}, w * 2.5);
        settled_q = joints;
        ++clean_hits;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }

      auto uv_fused = uv_est.estimate(label);
      if (!uv_fused.has_value() || clean_hits == 0) {break;}

      const auto [cam_pos, r_opt] =
        umeonigiri_grasp::eye_in_hand_camera_pose(settled_q, arm_geom_, cam_cfg_.to_mount());
      const auto ibvs = umeonigiri_grasp::compute_overhead_ibvs_step(
        (*uv_fused)[0],
        (*uv_fused)[1],
          obj_z,
          cam_pos,
          r_opt,
          intr,
          grasp_cfg_.ibvs_gain,
          0.06);
      if (!ibvs.valid) {break;}

      {
        std::lock_guard<std::mutex> lk(mtx_);
        last_align_err_mm_ = std::round(ibvs.metric_err_m * 100000.0) / 100.0;
        last_ibvs_px_err_ = std::round(ibvs.pixel_err * 100.0) / 100.0;
      }

      const bool converged =
        (ibvs.pixel_err <= grasp_cfg_.align_pixel_tolerance_px &&
        ibvs.metric_err_m <= grasp_cfg_.align_tolerance_m);

      // Use undamped ray hit once converged (or on final iteration) to remove residual gain lag.
      refined = (converged || iter + 1 == grasp_cfg_.max_align_iters) ?
        ibvs.raw_target_xy_est : ibvs.target_xy_est;
      ibvs_updated = true;
      res.visual_seen = true;
      res.converged = converged;
      res.xy_err_m = ibvs.metric_err_m;
      res.px_err = ibvs.pixel_err;

      RCLCPP_INFO(
          this->get_logger(),
          "Overhead IBVS iter %d: px_err=%.2f px, xy_err=%.3f mm (%d hits) -> (%.4f, %.4f)",
          iter + 1,
          ibvs.pixel_err,
          ibvs.metric_err_m * 1000.0,
          clean_hits,
          refined[0],
          refined[1]);

      {
        std::lock_guard<std::mutex> lk(mtx_);
        latest_target_xyz_ = refined;
      }

      if (converged) {
        break;
      }

      Joint4 cur_q{};
      {
        std::lock_guard<std::mutex> lk(mtx_);
        cur_q = current_joints_;
      }
      auto hover_plan = umeonigiri_grasp::build_grasp_plan(
          refined, grasp_cfg_, arm_geom_, cur_q, cam_cfg_.to_mount());
      if (!hover_plan.has_value()) {break;}
      update_planned_visuals(*hover_plan);
      if (hover_plan->inspect_xyz.has_value() && hover_plan->inspect_joints.has_value()) {
        if (!move_cartesian_linear(
                *hover_plan->inspect_xyz,
                grasp_cfg_.tip_pitch_rad,
                *hover_plan->inspect_joints,
                grasp_cfg_.strict_vertical_pitch,
                0.28))
        {
          break;
        }
      } else {
        break;
      }
    }

    // Stage-2 close-range IBVS lock (clamped >= approach_height_m + 10 mm to clear tall objects)
    // runs whenever Stage-1 residual exceeds 1.5 mm before horizontal TCP shift & vertical descent.
    const double safe_fine_h = std::max(
        grasp_cfg_.fine_inspect_height_m, grasp_cfg_.approach_height_m + 0.010);
    if (ibvs_updated && grasp_cfg_.two_stage_ibvs &&
      (!res.converged || res.xy_err_m > 0.0015) &&
      safe_fine_h < grasp_cfg_.inspect_height_m - 0.015)
    {
      GraspConfig fine_cfg = grasp_cfg_;
      fine_cfg.inspect_height_m = safe_fine_h;
      for (int fine_iter = 0; fine_iter < 2 && rclcpp::ok(); ++fine_iter) {
        Joint4 cur_q{};
        {
          std::lock_guard<std::mutex> lk(mtx_);
          cur_q = current_joints_;
        }
        auto fine_plan = umeonigiri_grasp::build_grasp_plan(
            refined, fine_cfg, arm_geom_, cur_q, cam_cfg_.to_mount());
        if (!fine_plan.has_value() || !fine_plan->inspect_xyz.has_value() ||
          !fine_plan->inspect_joints.has_value())
        {
          break;
        }
        if (!move_cartesian_linear(
                *fine_plan->inspect_xyz,
                grasp_cfg_.tip_pitch_rad,
                *fine_plan->inspect_joints,
                grasp_cfg_.strict_vertical_pitch,
                0.22))
        {
          break;
        }
        std::this_thread::sleep_for(
            std::chrono::duration<double>(grasp_cfg_.align_settle_sec));

        TargetPoseEstimator fine_uv(4, 0.75, 45.0);
        int fine_hits = 0;
        double fine_last_ros = -1.0;
        Joint4 fine_q{};
        const double fine_dl = monotonic_sec() + 0.60;
        while (fine_hits < 2 && monotonic_sec() < fine_dl && rclcpp::ok()) {
          std::vector<DetectionItem> items;
          double stamp = 0.0, det_ros = 0.0;
          Joint4 j{};
          bool stat = true;
          {
            std::lock_guard<std::mutex> lk(mtx_);
            items = latest_detections_;
            stamp = latest_det_stamp_;
            det_ros = latest_det_ros_sec_;
            j = joint_interp_.lookup(det_ros, current_joints_);
            stat = joint_interp_.is_stationary(0.03, 0.004);
          }
          if (monotonic_sec() - stamp > 0.6 || !stat ||
            (det_ros > 0.0 && det_ros <= fine_last_ros))
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
          }
          fine_last_ros = det_ros;
          auto cand = umeonigiri_grasp::select_nearest_visual_landmark(
              items, target_classes_, min_conf_, max_width_ratio_,
              cam_cfg_, j, refined, arm_geom_, 0.065);
          if (!cand.has_value()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
          }
          fine_uv.add_observation(label, Vec3{cand->cx, cand->cy, 0.0}, 1.0);
          fine_q = j;
          ++fine_hits;
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        auto fuv = fine_uv.estimate(label);
        if (!fuv.has_value() || fine_hits == 0) {break;}
        const auto [fcam, fropt] =
          umeonigiri_grasp::eye_in_hand_camera_pose(fine_q, arm_geom_, cam_cfg_.to_mount());
        const auto fibvs = umeonigiri_grasp::compute_overhead_ibvs_step(
          (*fuv)[0], (*fuv)[1], obj_z, fcam, fropt, intr, grasp_cfg_.ibvs_gain, 0.035);
        if (!fibvs.valid) {break;}
        refined = fibvs.raw_target_xy_est;
        res.xy_err_m = fibvs.metric_err_m;
        res.px_err = fibvs.pixel_err;
        res.converged = (fibvs.pixel_err <= grasp_cfg_.align_pixel_tolerance_px &&
          fibvs.metric_err_m <= grasp_cfg_.align_tolerance_m);
        RCLCPP_INFO(
            this->get_logger(),
            "Stage-2 fine IBVS iter %d (h=%.0fmm): px_err=%.2f px, xy_err=%.3f mm -> (%.4f, %.4f)",
            fine_iter + 1, safe_fine_h * 1000.0,
            fibvs.pixel_err, fibvs.metric_err_m * 1000.0, refined[0], refined[1]);
        if (res.converged) {break;}
      }
    }

    bool height_estimated = false;
    // Floor elevation in virtual_arm_base_link: 0.0 on benchtop, ~-0.248 m on mobile rover.
    const double z_shift = (grasp_cfg_.grasp_plane_z <
      0.0) ? (grasp_cfg_.grasp_plane_z - 0.042) : 0.0;
    if (ibvs_updated && scan_joints.has_value() && scan_u >= 0.0 && scan_v >= 0.0) {
      const auto [scan_cam, scan_ropt] =
        umeonigiri_grasp::eye_in_hand_camera_pose(*scan_joints, arm_geom_, cam_cfg_.to_mount());
      auto z_top = umeonigiri_grasp::estimate_height_from_oblique_ray(
          scan_u, scan_v, scan_cam, scan_ropt, refined, intr,
          0.024 + z_shift, 0.130 + z_shift);
      if (z_top.has_value()) {
        // Keep TCP <= 12 mm below estimated z_top so the CAD wrist (27.2 mm above TCP)
        // always clears tall necks/caps (+15 mm margin) while low floor trash descends to 24 mm.
        refined[2] = umeonigiri_grasp::compute_safe_grasp_z_from_top(
            *z_top, 0.012, 0.024 + z_shift, 0.078 + z_shift, z_shift);
        height_estimated = true;
        {
          std::lock_guard<std::mutex> lk(mtx_);
          latest_target_xyz_ = refined;
        }
        RCLCPP_INFO(
            this->get_logger(),
            "Estimated top Z=%.1f mm -> grasp Z=%.1f mm via oblique-ray parallax (was %.1f mm)",
          (*z_top) * 1000.0, refined[2] * 1000.0, obj_z * 1000.0);
      }
    }

    // Active-parallax fallback: shift camera laterally by 5.5 cm at inspect height and
    // triangulate metric object height Z when oblique scan height was unavailable.
    if (ibvs_updated && !height_estimated && grasp_cfg_.active_parallax_enabled) {
      Joint4 q_center{};
      {
        std::lock_guard<std::mutex> lk(mtx_);
        q_center = current_joints_;
      }
      const auto [cam1, ropt1] =
        umeonigiri_grasp::eye_in_hand_camera_pose(q_center, arm_geom_, cam_cfg_.to_mount());
      const double lat_shift = 0.055;
      const Vec3 shifted_tgt{refined[0], refined[1] + lat_shift, refined[2]};
      auto shift_plan = umeonigiri_grasp::build_grasp_plan(
          shifted_tgt, grasp_cfg_, arm_geom_, q_center, cam_cfg_.to_mount());
      if (shift_plan.has_value() && shift_plan->inspect_xyz.has_value() &&
        shift_plan->inspect_joints.has_value() &&
        move_cartesian_linear(
            *shift_plan->inspect_xyz, grasp_cfg_.tip_pitch_rad,
            *shift_plan->inspect_joints, grasp_cfg_.strict_vertical_pitch, 0.25))
      {
        std::this_thread::sleep_for(std::chrono::duration<double>(grasp_cfg_.align_settle_sec));
        const double after_settle_t = monotonic_sec();
        std::vector<DetectionItem> items2;
        Joint4 q2{};
        bool got_fresh = false;
        const double parallax_dl = after_settle_t + 0.50;
        while (monotonic_sec() < parallax_dl && rclcpp::ok()) {
          {
            std::lock_guard<std::mutex> lk(mtx_);
            if (latest_det_stamp_ > after_settle_t && joint_interp_.is_stationary(0.03, 0.004)) {
              items2 = latest_detections_;
              q2 = joint_interp_.lookup(latest_det_ros_sec_, current_joints_);
              got_fresh = true;
            }
          }
          if (got_fresh) {break;}
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        auto cand2 = got_fresh ? umeonigiri_grasp::select_nearest_visual_landmark(
            items2, target_classes_, min_conf_, max_width_ratio_,
            cam_cfg_, q2, refined, arm_geom_, 0.08) : std::nullopt;
        if (cand2.has_value()) {
          const auto [cam2, ropt2] =
            umeonigiri_grasp::eye_in_hand_camera_pose(q2, arm_geom_, cam_cfg_.to_mount());
          auto tri = umeonigiri_grasp::triangulate_two_view_3d(
              intr.cx(), intr.cy(), cam1, ropt1,
              cand2->cx, cand2->cy, cam2, ropt2,
              z_shift, intr, 0.030);
          if (tri.has_value() && tri->height_above_floor_m >= 0.012 &&
            tri->height_above_floor_m <= 0.14)
          {
            refined[2] = umeonigiri_grasp::compute_safe_grasp_z_from_top(
                tri->xyz[2], 0.032, 0.026 + z_shift, 0.066 + z_shift, z_shift);
            height_estimated = true;
            {
              std::lock_guard<std::mutex> lk(mtx_);
              latest_target_xyz_ = refined;
            }
            RCLCPP_INFO(
                this->get_logger(),
                "Active-parallax triangulation: height=%.1f mm (gap=%.1f mm) -> grasp Z=%.1f mm",
                tri->height_above_floor_m * 1000.0,
                tri->ray_gap_m * 1000.0,
                refined[2] * 1000.0);
          }
        }
      }
    }
    res.xyz = refined;
    return res;
  }

  void execute_pick_and_place(
    const Vec3 & initial_target_xyz,
    const std::string & label,
    double scan_u = -1.0,
    double scan_v = -1.0,
    const std::optional<Joint4> & scan_joints_in = std::nullopt,
    const std::optional<BasePose2D> & odom_at_det = std::nullopt,
    double target_theta = 0.0)
  {
    bool mission_done = false;
    bool cycle_completed = false;
    try {
      Vec3 target_xyz = initial_target_xyz;
      std::optional<Joint4> scan_joints = scan_joints_in;

      bool stop_detect_active = false;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        stop_detect_active = stop_on_detect_;
      }

      // 1. Brake and wait until the mobile base is completely stationary before moving the arm.
      if (stop_detect_active) {
        set_state("STOPPING");
        brake_and_settle_base(0.80);

        // Compensate initial target for braking displacement measured on /odom.
        bool has_stop_odom = false;
        BasePose2D odom_at_stop{};
        {
          std::lock_guard<std::mutex> lk(mtx_);
          has_stop_odom = has_odom_;
          odom_at_stop = odom_pose_;
        }
        if (odom_at_det.has_value() && has_stop_odom) {
          target_xyz = umeonigiri_grasp::compensate_target_for_base_motion(
              target_xyz, *odom_at_det, odom_at_stop, arm_mount_x_, arm_mount_y_);
          if (std::isfinite(target_theta) && std::abs(target_theta) >= 1e-4) {
            target_theta = umeonigiri_grasp::wrap_angle_pi(
                target_theta - (odom_at_stop.yaw - odom_at_det->yaw));
          }
        }

        // 2. Closed-loop whole-body base alignment (up to 2 turn-then-drive passes) so the
        //    target sits squarely centered in front of the arm before starting pre-grasp.
        for (int base_iter = 0; base_iter < 2 && rclcpp::ok(); ++base_iter) {
          auto fresh = reacquire_stationary_target(target_xyz, 0.30);
          if (fresh.has_value()) {
            target_xyz = std::get<0>(*fresh);
            scan_u = std::get<1>(*fresh);
            scan_v = std::get<2>(*fresh);
            scan_joints = std::get<3>(*fresh);
            if (std::isfinite(std::get<4>(*fresh)) && std::abs(std::get<4>(*fresh)) >= 1e-4) {
              target_theta = std::get<4>(*fresh);
            }
          }

          const auto maneuver = umeonigiri_grasp::compute_base_alignment_maneuver(
              target_xyz, grasp_cfg_.workspace_min_r, grasp_cfg_.workspace_max_r,
              arm_mount_x_, arm_mount_y_, 0.045, 1.20, 0.50);
          if (!maneuver.needed) {
            if (fresh.has_value()) {break;}
            // Target not seen at standstill: back up once to bring an overshot object into FOV.
            if (base_iter == 0 && odom_at_det.has_value()) {
              RCLCPP_WARN(
                  this->get_logger(),
                  "Target not visible at standstill; backing up 0.14 m to re-acquire.");
              set_state("BACKING_UP");
              shift_base_by(-0.14, 0.12);
              continue;
            }
            break;
          }

          BasePose2D odom_before{};
          bool have_odom = false;
          {
            std::lock_guard<std::mutex> lk(mtx_);
            odom_before = odom_pose_;
            have_odom = has_odom_;
          }
          RCLCPP_INFO(
              this->get_logger(),
              "Base align iter %d: target=(%.3f, %.3f) -> turn=%+.1f deg, drive=%+.3f m",
              base_iter + 1, target_xyz[0], target_xyz[1],
              maneuver.turn_rad * (180.0 / umeonigiri_grasp::kPi), maneuver.drive_m);
          set_state("BASE_ALIGN");
          bool any_moved = false;
          if (std::abs(maneuver.turn_rad) > 0.03) {
            any_moved = rotate_base_by(maneuver.turn_rad, 1.05) || any_moved;
          }
          if (std::abs(maneuver.drive_m) > 0.02) {
            any_moved = shift_base_by(maneuver.drive_m, 0.12) || any_moved;
          }
          if (!any_moved) {
            RCLCPP_WARN(
                this->get_logger(),
                "Base alignment blocked by map wall safety guard; attempting arm grasp from current pose.");
            break;
          }

          umeonigiri_grasp::invalidate_scan_observation(scan_u, scan_v, scan_joints);
          if (have_odom) {
            BasePose2D odom_after{};
            {
              std::lock_guard<std::mutex> lk(mtx_);
              odom_after = odom_pose_;
            }
            target_xyz = umeonigiri_grasp::compensate_target_for_base_motion(
                target_xyz, odom_before, odom_after, arm_mount_x_, arm_mount_y_);
            if (std::isfinite(target_theta) && std::abs(target_theta) >= 1e-4) {
              target_theta = umeonigiri_grasp::wrap_angle_pi(
                  target_theta - (odom_after.yaw - odom_before.yaw));
            }
          }
        }

        // Final stationary visual refresh after chassis alignment.
        auto final_fresh = reacquire_stationary_target(target_xyz, 0.35);
        if (final_fresh.has_value()) {
          target_xyz = std::get<0>(*final_fresh);
          scan_u = std::get<1>(*final_fresh);
          scan_v = std::get<2>(*final_fresh);
          scan_joints = std::get<3>(*final_fresh);
          if (std::isfinite(std::get<4>(*final_fresh)) &&
            std::abs(std::get<4>(*final_fresh)) >= 1e-4)
          {
            target_theta = std::get<4>(*final_fresh);
          }
        }
      }

      Joint4 cur_q{};
      size_t picked_so_far = 0;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        cur_q = current_joints_;
        picked_so_far = picked_models_.size();
      }

      std::optional<GraspPlan> plan;
      Vec3 refined_xyz = target_xyz;
      bool overhead_verified = !grasp_cfg_.visual_align_enabled;

      // Allow up to 2 overhead alignment attempts; if camera cannot confirm we are directly
      // above the object, reposition the chassis and retry instead of descending blindly.
      for (int attempt = 0; attempt < 2 && rclcpp::ok(); ++attempt) {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          cur_q = current_joints_;
        }
        plan = umeonigiri_grasp::build_grasp_plan(
            target_xyz, grasp_cfg_, arm_geom_, cur_q, cam_cfg_.to_mount());
        if (!plan.has_value()) {
          RCLCPP_WARN(
              this->get_logger(),
              "Target %s at (%.3f, %.3f, %.3f) unreachable with strict vertical wrist.",
              label.c_str(), target_xyz[0], target_xyz[1], target_xyz[2]);
          goto cleanup;
        }

        update_planned_visuals(*plan);
        {
          std_msgs::msg::String tmsg;
          tmsg.data = label;
          target_pub_->publish(tmsg);
        }
        const std::string progress_str = (grasp_cfg_.mission_target_count > 0) ?
          (std::to_string(picked_so_far + 1) + "/" +
          std::to_string(grasp_cfg_.mission_target_count)) :
          ("#" + std::to_string(picked_so_far + 1));
        RCLCPP_INFO(
            this->get_logger(),
            "Picking [%s] %s at (%.3f, %.3f, %.3f) (attempt %d)",
            progress_str.c_str(),
            label.c_str(),
            target_xyz[0],
            target_xyz[1],
            target_xyz[2],
            attempt + 1);

        set_state("PRE_GRASP");
        command_gripper(grasp_cfg_.gripper_open_m);

        // Move to camera-centered overhead inspection hover (wrist pitch = pi).
        const Joint4 stage1_q =
          (grasp_cfg_.visual_align_enabled && plan->inspect_joints.has_value()) ?
          *plan->inspect_joints :
          plan->pre_grasp_joints;
        if (!move_joint_quintic(stage1_q)) {goto cleanup;}

        set_state("VISUAL_ALIGN");
        const RefineResult ref =
          refine_target_eye_in_hand(target_xyz, label, scan_u, scan_v, scan_joints);
        refined_xyz = ref.xyz;

        // Require visual confirmation directly overhead (<= 18 mm residual) before descending.
        if (ref.visual_seen && (ref.converged || ref.xy_err_m <= 0.018)) {
          overhead_verified = true;
          break;
        }

        RCLCPP_WARN(
            this->get_logger(),
            "Overhead alignment not verified (seen=%s, xy_err=%.1f mm); %s",
            ref.visual_seen ? "true" : "false",
            ref.xy_err_m * 1000.0,
          (attempt == 0 && stop_detect_active) ? "re-aligning mobile base." : "aborting grasp.");

        if (attempt == 0 && stop_detect_active) {
          // Return arm to scan posture, shift chassis toward latest estimate, and retry once.
          move_joint_quintic(grasp_cfg_.look_floor_joints);
          const Vec3 retry_hint = ref.visual_seen ? refined_xyz : target_xyz;
          const auto m = umeonigiri_grasp::compute_base_alignment_maneuver(
              retry_hint, grasp_cfg_.workspace_min_r, grasp_cfg_.workspace_max_r,
              arm_mount_x_, arm_mount_y_, 0.025, 1.20, 0.45);
          if (m.needed) {
            set_state("BASE_ALIGN");
            if (std::abs(m.turn_rad) > 0.03) {rotate_base_by(m.turn_rad, 0.90);}
            if (std::abs(m.drive_m) > 0.02) {shift_base_by(m.drive_m, 0.10);}

            umeonigiri_grasp::invalidate_scan_observation(scan_u, scan_v, scan_joints);
          }
          auto re = reacquire_stationary_target(retry_hint, 0.40);
          if (re.has_value()) {
            target_xyz = std::get<0>(*re);
            scan_u = std::get<1>(*re);
            scan_v = std::get<2>(*re);
            scan_joints = std::get<3>(*re);
            continue;
          }
        }
        break;
      }

      if (!overhead_verified) {
        RCLCPP_WARN(
            this->get_logger(),
            "Skipping descent for %s because overhead alignment did not converge.",
            label.c_str());
        {
          std::lock_guard<std::mutex> lk(mtx_);
          failed_positions_.push_back(FailedPosition{refined_xyz, monotonic_sec() + 30.0});
          spatial_tracker_.remove_near(refined_xyz, grasp_cfg_.picked_exclusion_radius_m);
        }
        goto cleanup;
      }
      {
        std::lock_guard<std::mutex> lk(mtx_);
        cur_q = current_joints_;
      }
      auto final_plan_opt = umeonigiri_grasp::build_grasp_plan(
          refined_xyz, grasp_cfg_, arm_geom_, cur_q, cam_cfg_.to_mount());
      if (!final_plan_opt.has_value()) {
        RCLCPP_WARN(
            this->get_logger(),
            "Refined target %s at (%.3f, %.3f, %.3f) is unreachable; aborting descent.",
            label.c_str(), refined_xyz[0], refined_xyz[1], refined_xyz[2]);
        goto cleanup;
      }
      const GraspPlan final_plan = *final_plan_opt;
      update_planned_visuals(final_plan);

      // Strictly horizontal translation from camera-hover to TCP-over-target pre_grasp (pitch = pi).
      if (grasp_cfg_.visual_align_enabled && final_plan.inspect_joints.has_value()) {
        if (!move_cartesian_linear(
                final_plan.pre_grasp_xyz,
                grasp_cfg_.tip_pitch_rad,
                final_plan.pre_grasp_joints,
                grasp_cfg_.strict_vertical_pitch,
                0.30))
        {
          goto cleanup;
        }
      }

      // Strictly vertical Cartesian-linear descent (wrist straight down: pitch = pi, 0 deg tilt).
      set_state("GRASPING");
      if (!move_cartesian_linear(
              final_plan.target_xyz,
              grasp_cfg_.tip_pitch_rad,
              final_plan.grasp_joints,
              grasp_cfg_.strict_vertical_pitch,
              0.22))
      {
        goto cleanup;
      }

      bool grasp_succeeded = false;
      const int max_tries = 1 + std::max(0, grasp_cfg_.max_grasp_retries);
      for (int grasp_try = 0; grasp_try < max_tries && rclcpp::ok(); ++grasp_try) {
        if (grasp_try > 0) {
          RCLCPP_INFO(
              this->get_logger(),
              "Retrying grasp for %s (%d/%d) after re-opening jaws.",
              label.c_str(), grasp_try + 1, max_tries);
          command_gripper(grasp_cfg_.gripper_open_m);
          if (!move_cartesian_linear(
                  final_plan.pre_grasp_xyz, grasp_cfg_.tip_pitch_rad,
                  final_plan.pre_grasp_joints, grasp_cfg_.strict_vertical_pitch, 0.20))
          {
            goto cleanup;
          }
          set_state("GRASPING");
          if (!move_cartesian_linear(
                  final_plan.target_xyz, grasp_cfg_.tip_pitch_rad,
                  final_plan.grasp_joints, grasp_cfg_.strict_vertical_pitch, 0.18))
          {
            goto cleanup;
          }
        }
        const double close_t = monotonic_sec();
        command_gripper(grasp_cfg_.gripper_close_m);

        bool verified_ok = true;
        std::string miss_reason;
        if (verify_grasp_) {
          bool fresh = false;
          bool attached = false;
          std::string res_json;
          const double res_deadline = monotonic_sec() + 0.15;
          while (rclcpp::ok()) {
            {
              std::lock_guard<std::mutex> lk(mtx_);
              fresh = (last_grasp_stamp_ >= close_t);
              attached = last_grasp_attached_;
              res_json = last_grasp_json_;
            }
            if (fresh || monotonic_sec() >= res_deadline) {break;}
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
          }
          verified_ok = (fresh && attached);
          miss_reason = res_json;
        } else {
          // Real hardware check: only enforce empty-jaw threshold when > 0 (requires closed-loop
          // gripper encoder feedback; open-loop serial bridges echo command 0.0 and disable this).
          std::this_thread::sleep_for(std::chrono::milliseconds(120));
          if (grasp_cfg_.gripper_empty_threshold_m > 0.0) {
            double grip_now = grasp_cfg_.gripper_open_m;
            {
              std::lock_guard<std::mutex> lk(mtx_);
              grip_now = gripper_pos_m_;
            }
            if (grip_now <= grasp_cfg_.gripper_empty_threshold_m) {
              verified_ok = false;
              miss_reason = "gripper_fully_closed_empty";
            }
          }
        }
        if (verified_ok) {
          grasp_succeeded = true;
          break;
        }
        RCLCPP_WARN(
            this->get_logger(),
            "Grasp verification failed for %s (%s) on try %d/%d.",
            label.c_str(), miss_reason.c_str(), grasp_try + 1, max_tries);
      }

      if (!grasp_succeeded) {
        set_state("GRASP_MISSED");
        {
          std::lock_guard<std::mutex> lk(mtx_);
          // Cooldown failed grasp location so unreachable/ungraspable targets do not spin-loop.
          failed_positions_.push_back(FailedPosition{refined_xyz, monotonic_sec() + 30.0});
          spatial_tracker_.remove_near(refined_xyz, grasp_cfg_.picked_exclusion_radius_m);
        }
        command_gripper(grasp_cfg_.gripper_open_m);
        move_cartesian_linear(
            final_plan.pre_grasp_xyz,
            grasp_cfg_.tip_pitch_rad,
            final_plan.pre_grasp_joints,
            grasp_cfg_.strict_vertical_pitch,
            0.10);
        move_joint_quintic(grasp_cfg_.look_floor_joints);
        goto cleanup;
      }


      // Strictly vertical Cartesian-linear lift before rotating to drop basket.
      set_state("LIFTING");
      if (!move_cartesian_linear(
              final_plan.lift_xyz,
              grasp_cfg_.tip_pitch_rad,
              final_plan.lift_joints,
              grasp_cfg_.strict_vertical_pitch,
              0.30))
      {
        goto cleanup;
      }

      // Transport directly over the configured collection bin (derived from drop_joints FK)
      // so mobile-rover onboard bin and benchtop basket profiles both release inside the bin.
      set_state("DROPPING");
      const auto drop_fk =
        umeonigiri_grasp::forward_kinematics_4dof(grasp_cfg_.drop_joints, arm_geom_);
      constexpr std::array<std::array<double, 2>, 3> kBinOffsets = {{
        {0.000, 0.000},
        {-0.020, 0.000},
        {0.020, 0.000},
      }};
      const auto & off = kBinOffsets[picked_so_far % kBinOffsets.size()];
      const Vec3 drop_above{drop_fk.x + off[0], drop_fk.y + off[1], drop_fk.z + 0.045};
      const Vec3 drop_place{drop_fk.x + off[0], drop_fk.y + off[1], drop_fk.z - 0.005};
      const auto drop_above_q = umeonigiri_grasp::solve_ik_4dof(
          drop_above, arm_geom_, true, final_plan.lift_joints,
          grasp_cfg_.tip_pitch_rad, grasp_cfg_.strict_vertical_pitch, grasp_cfg_.pitch_search_deg);
      const auto drop_place_q = drop_above_q.has_value() ?
        umeonigiri_grasp::solve_ik_4dof(
            drop_place, arm_geom_, true, *drop_above_q,
            grasp_cfg_.tip_pitch_rad, grasp_cfg_.strict_vertical_pitch,
            grasp_cfg_.pitch_search_deg) :
        std::nullopt;

      if (drop_above_q.has_value() && drop_place_q.has_value()) {
        // Insert high-clearance intermediate waypoint when elbow flips across vertical so the
        // forearm clears the top-mounted LiDAR (z=0.417 m) on the way to the rear bin.
        if (std::abs((*drop_above_q)[2] - final_plan.lift_joints[2]) > 1.5) {
          const umeonigiri_grasp::Joint4 clear_q{(*drop_above_q)[0], -0.15, 0.35, 0.50};
          if (!move_joint_quintic(clear_q)) {
            goto cleanup;
          }
        }
        if (!move_joint_quintic(*drop_above_q)) {
          goto cleanup;
        }
        if (!move_cartesian_linear(
                drop_place,
                grasp_cfg_.tip_pitch_rad,
                *drop_place_q,
                grasp_cfg_.strict_vertical_pitch,
                0.24))
        {
          goto cleanup;
        }
        command_gripper(grasp_cfg_.gripper_open_m);
        std::this_thread::sleep_for(std::chrono::milliseconds(140));
        // Clear basket rim vertically before rotating back to scan/stow posture.
        move_cartesian_linear(
            drop_above,
            grasp_cfg_.tip_pitch_rad,
            *drop_above_q,
            grasp_cfg_.strict_vertical_pitch,
            0.30);
      } else {
        if (!move_joint_quintic(final_plan.drop_joints)) {
          goto cleanup;
        }
        command_gripper(grasp_cfg_.gripper_open_m);
        std::this_thread::sleep_for(std::chrono::milliseconds(140));
      }

      {
        std::lock_guard<std::mutex> lk(mtx_);
        picked_models_.push_back(label);
        if (grasp_cfg_.mission_target_count > 0) {
          picked_positions_.push_back(refined_xyz);
        }
        spatial_tracker_.remove_near(refined_xyz, grasp_cfg_.picked_exclusion_radius_m);
        mission_done =
          (grasp_cfg_.mission_target_count > 0 &&
          static_cast<int>(picked_models_.size()) >= grasp_cfg_.mission_target_count);
      }

      cycle_completed = true;
      if (mission_done) {
        set_state("MISSION_COMPLETE");
        RCLCPP_INFO(
            this->get_logger(),
            "All %d visual targets collected! Moving to stow.",
            grasp_cfg_.mission_target_count);
        move_joint_quintic(grasp_cfg_.stow_joints);
      } else {
        set_state("RETURN_SCAN");
        move_joint_quintic(grasp_cfg_.look_floor_joints);
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(this->get_logger(), "Pick-and-place exception: %s", ex.what());
    } catch (...) {
      RCLCPP_ERROR(this->get_logger(), "Pick-and-place unknown exception.");
    }

cleanup:
    if (!cycle_completed && !mission_done && rclcpp::ok()) {
      const bool estop_active = estop_active_.load();
      set_state(umeonigiri_grasp::cleanup_state_name(estop_active));
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      if (umeonigiri_grasp::cleanup_motion_allowed(estop_active)) {
        Joint4 q_now{};
        {
          std::lock_guard<std::mutex> lk(mtx_);
          q_now = current_joints_;
        }
        // Route through a high-clearance waypoint if returning from a flipped elbow (e.g. drop pose)
        // so the forearm clears the top-mounted LiDAR.
        if (std::abs(grasp_cfg_.look_floor_joints[2] - q_now[2]) > 1.5) {
          const Joint4 clear_q{q_now[0], 0.0, 0.0, 0.0};
          move_joint_quintic(clear_q);
        }
        command_gripper(grasp_cfg_.gripper_open_m);
        move_joint_quintic(grasp_cfg_.look_floor_joints);
      }
    }
    last_cycle_end_.store(monotonic_sec());
    {
      std::lock_guard<std::mutex> lk(mtx_);
      gate_.reset();
      gate_dirty_ = false;
      busy_ = false;
      planned_waypoints_.clear();
      planned_tcp_pts_.clear();
    }
    if (!mission_done) {
      set_state(estop_active_.load() ? "ESTOP" : "SEARCHING");
    }
  }

  nav_msgs::msg::Path to_path_msg(const std::vector<Vec3> & pts, const rclcpp::Time & now) const
  {
    nav_msgs::msg::Path p;
    p.header.stamp = now;
    p.header.frame_id = base_frame_;
    p.poses.reserve(pts.size());
    for (const auto & pt : pts) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = p.header;
      ps.pose.position.x = pt[0];
      ps.pose.position.y = pt[1];
      ps.pose.position.z = pt[2];
      ps.pose.orientation.w = 1.0;
      p.poses.push_back(std::move(ps));
    }
    return p;
  }

  void publish_rviz_visuals()
  {
    const bool want_markers = marker_pub_->get_subscription_count() > 0;
    const bool want_tcp_path = tcp_path_pub_->get_subscription_count() > 0;
    const bool want_planned_path = planned_path_pub_->get_subscription_count() > 0;
    const bool want_telemetry = telemetry_pub_->get_subscription_count() > 0;
    if (!want_markers && !want_tcp_path && !want_planned_path && !want_telemetry) {
      return;
    }
    const bool rviz_active = want_markers || want_tcp_path || want_planned_path;
    const int telem_div = std::max(1, static_cast<int>(std::llround(rviz_rate_hz_ / 15.0)));
    bool emit_telemetry = false;
    if (want_telemetry) {
      const int cur_cnt = telem_counter_.fetch_add(1) + 1;
      if (cur_cnt >= telem_div) {
        telem_counter_.store(0);
        emit_telemetry = true;
      }
    }
    if (!rviz_active && !emit_telemetry) {
      return;
    }

    Joint4 joints{};
    std::vector<Vec3> trail_pts;
    std::vector<Vec3> planned_pts;
    std::vector<std::pair<std::string, Vec3>> waypoints;
    std::vector<std::tuple<std::string, double, Vec3, bool>> det3d;
    std::string state;
    std::string label;
    std::vector<std::string> picked;
    std::optional<double> align_mm;
    std::optional<double> ibvs_px;
    std::optional<Vec3> target_xyz;
    double gripper_m = 0.04;
    bool busy = false;
    bool stop_detect_copy = true;
    bool stationary = false;
    std::string grasp_summary;

    {
      std::lock_guard<std::mutex> lk(mtx_);
      joints = current_joints_;
      gripper_m = gripper_pos_m_;
      busy = busy_;
      stop_detect_copy = stop_on_detect_;
      stationary = joint_interp_.is_stationary(0.05, 0.005);
      if (want_tcp_path) {
        trail_pts.assign(tcp_trail_.begin(), tcp_trail_.end());
      }
      if (want_planned_path) {
        planned_pts = planned_tcp_pts_;
      }
      if (want_markers) {
        waypoints = planned_waypoints_;
        det3d = latest_detected_3d_;
      }
      state = state_;
      label = latest_label_;
      picked = picked_models_;
      align_mm = last_align_err_mm_;
      ibvs_px = last_ibvs_px_err_;
      target_xyz = latest_target_xyz_;
      grasp_summary = last_grasp_summary_;
    }

    const auto now = this->get_clock()->now();
    const auto fk = umeonigiri_grasp::forward_kinematics_4dof(joints, arm_geom_);
    const double pitch_err_deg =
      std::abs(umeonigiri_grasp::wrist_pitch_error_rad(joints, grasp_cfg_.tip_pitch_rad)) *
      (180.0 / umeonigiri_grasp::kPi);

    if (want_markers) {
      visualization_msgs::msg::MarkerArray ma;
      int id = 0;

      // 1. Live TCP marker
      {
        visualization_msgs::msg::Marker m;
        m.header.stamp = now;
        m.header.frame_id = base_frame_;
        m.ns = "tcp";
        m.id = id++;
        m.type = visualization_msgs::msg::Marker::SPHERE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = fk.x;
        m.pose.position.y = fk.y;
        m.pose.position.z = fk.z;
        m.pose.orientation.w = 1.0;
        m.scale.x = m.scale.y = m.scale.z = 0.016;
        m.color.r = 0.05f;
        m.color.g = 0.90f;
        m.color.b = 1.0f;
        m.color.a = 0.95f;
        ma.markers.push_back(std::move(m));
      }

      // 2. Detected 3D targets
      for (const auto & [dlabel, score, xyz, active] : det3d) {
        visualization_msgs::msg::Marker m;
        m.header.stamp = now;
        m.header.frame_id = base_frame_;
        m.ns = "targets";
        m.id = id++;
        m.type = visualization_msgs::msg::Marker::CYLINDER;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = xyz[0];
        m.pose.position.y = xyz[1];
        m.pose.position.z = xyz[2];
        m.pose.orientation.w = 1.0;
        m.scale.x = m.scale.y = 0.052;
        m.scale.z = 0.010;
        m.color.r = active ? 0.10f : 0.45f;
        m.color.g = active ? 0.95f : 0.45f;
        m.color.b = active ? 0.35f : 0.45f;
        m.color.a = 0.85f;
        ma.markers.push_back(std::move(m));
        (void)dlabel;
        (void)score;
      }

      // 3. Planned waypoints
      for (const auto & [wname, wxyz] : waypoints) {
        visualization_msgs::msg::Marker m;
        m.header.stamp = now;
        m.header.frame_id = base_frame_;
        m.ns = "waypoints";
        m.id = id++;
        m.type = visualization_msgs::msg::Marker::SPHERE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = wxyz[0];
        m.pose.position.y = wxyz[1];
        m.pose.position.z = wxyz[2];
        m.pose.orientation.w = 1.0;
        m.scale.x = m.scale.y = m.scale.z = 0.018;
        m.color.r = 1.0f;
        m.color.g = 0.72f;
        m.color.b = 0.08f;
        m.color.a = 0.90f;
        ma.markers.push_back(std::move(m));
        (void)wname;
      }

      // 4. Floating HUD text
      {
        visualization_msgs::msg::Marker m;
        m.header.stamp = now;
        m.header.frame_id = base_frame_;
        m.ns = "hud";
        m.id = id++;
        m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = 0.0;
        m.pose.position.y = 0.0;
        m.pose.position.z = 0.48;
        m.pose.orientation.w = 1.0;
        m.scale.z = 0.032;
        m.color.r = 0.95f;
        m.color.g = 0.98f;
        m.color.b = 1.0f;
        m.color.a = 1.0f;
        std::ostringstream oss;
        if (grasp_cfg_.mission_target_count > 0) {
          oss << state << " [" << picked.size() << "/" << grasp_cfg_.mission_target_count << "]";
        } else {
          oss << state << " [#" << picked.size() << "]";
        }
        if (!label.empty()) {oss << " " << label;}
        if (align_mm.has_value()) {
          oss << " align=" << std::fixed << std::setprecision(2) << *align_mm << "mm";
        }
        oss << " pitch_err=" << std::fixed << std::setprecision(2) << pitch_err_deg << "deg";
        m.text = oss.str();
        ma.markers.push_back(std::move(m));
      }

      marker_pub_->publish(ma);
    }
    if (want_tcp_path) {
      tcp_path_pub_->publish(to_path_msg(trail_pts, now));
    }
    if (want_planned_path) {
      planned_path_pub_->publish(to_path_msg(planned_pts, now));
    }

    // Publish telemetry JSON only when subscribed (rate-gated before mutex lock above)
    if (emit_telemetry) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(1)
          << "{\"state\":\"" << json_escape(state) << "\""
          << ",\"target\":\"" << json_escape(label) << "\""
          << ",\"busy\":" << (busy ? "true" : "false")
          << ",\"stop_on_detect\":" << (stop_detect_copy ? "true" : "false")
          << ",\"stationary\":" << (stationary ? "true" : "false")
          << ",\"picked_count\":" << picked.size()
          << ",\"mission_total\":" << grasp_cfg_.mission_target_count
          << ",\"picked\":[";
      for (size_t i = 0; i < picked.size(); ++i) {
        if (i > 0) {oss << ",";}
        oss << "\"" << json_escape(picked[i]) << "\"";
      }
      oss << "],\"tcp_mm\":[" << fk.x * 1000.0 << "," << fk.y * 1000.0 << "," << fk.z * 1000.0
          << "],\"wrist_pitch_err_deg\":" << std::setprecision(3) << pitch_err_deg
          << ",\"target_xyz_mm\":";
      if (target_xyz.has_value()) {
        oss << std::setprecision(1)
            << "[" << (*target_xyz)[0] * 1000.0 << "," << (*target_xyz)[1] * 1000.0 << ","
            << (*target_xyz)[2] * 1000.0 << "]";
      } else {
        oss << "null";
      }
      oss << ",\"align_err_mm\":";
      if (align_mm.has_value() && std::isfinite(*align_mm)) {
        oss << std::setprecision(2) << *align_mm;
      } else {
        oss << "null";
      }
      oss << ",\"ibvs_px_err\":";
      if (ibvs_px.has_value() && std::isfinite(*ibvs_px)) {
        oss << std::setprecision(2) << *ibvs_px;
      } else {
        oss << "null";
      }
      oss << ",\"joints_rad\":[" << std::setprecision(4)
          << joints[0] << "," << joints[1] << "," << joints[2] << "," << joints[3]
          << "],\"gripper_m\":" << gripper_m
          << ",\"last_grasp\":\"" << json_escape(grasp_summary) << "\"}";
      std_msgs::msg::String tmsg;
      tmsg.data = oss.str();
      telemetry_pub_->publish(tmsg);
    }
  }

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::CallbackGroup::SharedPtr det_cb_group_;
  rclcpp::CallbackGroup::SharedPtr rviz_cb_group_;
  std::mutex mtx_;

  bool auto_start_ = true;
  bool stop_on_detect_ = true;
  bool init_look_floor_ = true;
  bool geometry_verified_ = true;
  bool verify_grasp_ = true;
  std::string base_frame_ = "virtual_arm_base_link";
  double vel_scale_ = 0.85;
  double acc_scale_ = 0.85;
  double lin_vel_scale_ = 0.55;
  double lin_acc_scale_ = 0.45;
  double rviz_rate_hz_ = 60.0;

  CameraConfig cam_cfg_;
  GraspConfig grasp_cfg_;
  ArmGeometry arm_geom_;
  double detect_stop_max_r_ = 0.65;
  double arm_mount_x_ = 0.0419;
  double arm_mount_y_ = 0.0;
  BasePose2D odom_pose_{};
  double odom_vx_ = 0.0;
  double odom_wz_ = 0.0;
  bool has_odom_ = false;
  bool map_wall_avoidance_enabled_ = true;
  bool require_map_for_base_motion_ = false;
  std::string map_frame_ = "map";
  std::string robot_base_frame_ = "base_footprint";
  MapSafetyConfig map_safety_cfg_;
  std::shared_ptr<const OccupancyGrid2D> map_grid_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<std::string> target_classes_;
  double min_conf_ = 0.35;
  double max_width_ratio_ = 0.65;
  double self_mask_bottom_ratio_ = 0.30;
  double cooldown_sec_ = 0.35;
  StabilityGate gate_;
  bool gate_dirty_ = false;
  bool last_det_empty_ = true;

  bool busy_ = true;
  std::string state_ = "INIT_SCAN";
  std::atomic<double> last_cycle_end_{0.0};
  std::optional<Vec3> latest_target_xyz_;
  std::string latest_label_;
  std::vector<DetectionItem> latest_detections_;
  std::vector<std::tuple<std::string, double, Vec3, bool>> latest_detected_3d_;
  double latest_det_stamp_ = 0.0;
  double latest_det_ros_sec_ = 0.0;
  Joint4 current_joints_{};
  double gripper_pos_m_ = 0.04;
  bool joints_ready_ = false;
  JointStateInterpolator joint_interp_{256};
  SpatialTargetTracker spatial_tracker_{0.055, 12};

  std::vector<std::string> picked_models_;
  struct FailedPosition
  {
    Vec3 xyz;
    double expires_at_s{0.0};
  };
  std::vector<Vec3> picked_positions_;
  std::vector<FailedPosition> failed_positions_;
  std::vector<std::pair<std::string, Vec3>> planned_waypoints_;
  std::vector<Vec3> planned_tcp_pts_;
  std::deque<Vec3> tcp_trail_;
  std::optional<double> last_align_err_mm_;
  std::optional<double> last_ibvs_px_err_;
  std::string last_grasp_json_;
  bool last_grasp_attached_ = false;
  double last_grasp_stamp_ = 0.0;
  std::string last_grasp_summary_ = "IDLE";
  std::atomic<int> telem_counter_{0};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr telemetry_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr tcp_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr planned_path_pub_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayRobotState>::SharedPtr start_state_pub_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayRobotState>::SharedPtr goal_state_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr cmd_traj_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr arm_client_;
  rclcpp_action::Client<GripperCommand>::SharedPtr grip_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr det_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr grasp_res_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr stop_on_detect_srv_;
  std::atomic<bool> startup_launched_{false};
  std::atomic<bool> estop_active_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gate_pub_;
  rclcpp::TimerBase::SharedPtr gate_timer_;
  rclcpp::TimerBase::SharedPtr rviz_timer_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
};

}  // namespace umeonigiri_moveit_config

#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_moveit_config::AutoGraspNode)
#else
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<umeonigiri_moveit_config::AutoGraspNode>();
  // Long-running grasp/startup/reset sequences run on detached threads, so SingleThreadedExecutor
  // avoids MultiThreadedExecutor's 2-thread rcl_wait contention without blocking service callbacks.
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
#endif
