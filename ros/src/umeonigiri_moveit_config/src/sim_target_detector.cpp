// High-speed C++17 class-agnostic visual landmark, ground-plane homography parallax,
// and grasp-geometry detector node (zero custom training required).
// Fuses analytical floor-homography parallax (to reject flat floor texture & shadows),
// /map wall exclusion, Lab-color local segmentation + minAreaRect grasp width/yaw,
// and optional YOLO/FastSAM detections.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/object_hypothesis_with_pose.hpp"

#include "umeonigiri_moveit_config/arm_ik_4dof.hpp"
#include "umeonigiri_moveit_config/eye_in_hand_kinematics.hpp"
#include "umeonigiri_moveit_config/grasp_core.hpp"
#include "umeonigiri_moveit_config/map_safety.hpp"
#include "umeonigiri_moveit_config/parallax_object_detector.hpp"
#include "umeonigiri_moveit_config/temporal_landmark_filter.hpp"
#include "umeonigiri_moveit_config/visual_landmark_detector.hpp"

namespace
{

constexpr std::array<const char *, 4> kArmJointNames = {
  "virtual_joint1", "virtual_joint2", "virtual_joint3", "virtual_joint4"};

struct BasePose3D
{
  umeonigiri_grasp::Vec3 pos{0.0, 0.0, 0.0};
  umeonigiri_grasp::Mat3 rot{{{{1.0, 0.0, 0.0}}, {{0.0, 1.0, 0.0}}, {{0.0, 0.0, 1.0}}}};
};

double quat_to_yaw(const geometry_msgs::msg::Quaternion & q) noexcept
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

umeonigiri_grasp::Mat3 quat_to_mat3(const geometry_msgs::msg::Quaternion & q) noexcept
{
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (n < 1e-9) {
    return umeonigiri_grasp::Mat3{{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  }
  const double x = q.x / n;
  const double y = q.y / n;
  const double z = q.z / n;
  const double w = q.w / n;
  return umeonigiri_grasp::Mat3{{
    {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)},
    {2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)},
    {2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)},
  }};
}

class SimTargetDetectorNode : public rclcpp::Node {
public:
  SimTargetDetectorNode()
  : Node("sim_target_detector")
  {
    mode_ = this->declare_parameter<std::string>("detector_mode", "yolo_or_vision");
    const auto image_topic =
      this->declare_parameter<std::string>("image_topic", "/arm_camera/image_raw");
    const auto yolo_topic =
      this->declare_parameter<std::string>("yolo_topic", "/yolo/detections");
    min_area_px_ = this->declare_parameter<double>("min_area_px", 180.0);
    max_area_ratio_ = this->declare_parameter<double>("max_area_ratio", 0.25);
    yolo_stale_sec_ = this->declare_parameter<double>("yolo_stale_sec", 0.45);
    overhead_roi_lock_ = this->declare_parameter<bool>("overhead_roi_lock", true);
    overhead_roi_radius_px_ = this->declare_parameter<double>("overhead_roi_radius_px", 180.0);
    self_mask_bottom_ratio_ = std::clamp(
        this->declare_parameter<double>("self_mask_bottom_ratio", 0.30), 0.0, 0.45);
    publish_hud_ = this->declare_parameter<bool>("publish_hud", true);
    raw_hud_rate_hz_ = this->declare_parameter<double>("raw_hud_rate_hz", 15.0);
    idle_detect_rate_hz_ = this->declare_parameter<double>("idle_detect_rate_hz", 2.0);
    compressed_hud_rate_hz_ = this->declare_parameter<double>("compressed_hud_rate_hz", 10.0);
    compressed_hud_jpeg_quality_ = this->declare_parameter<int>("compressed_hud_jpeg_quality", 75);

    // Class-agnostic 3D geometry & parallax gating parameters.
    parallax_enabled_ = this->declare_parameter<bool>("parallax_enabled", true);
    parallax_hard_gate_ = this->declare_parameter<bool>("parallax_hard_gate", false);
    parallax_min_baseline_m_ = this->declare_parameter<double>("parallax_min_baseline_m", 0.025);
    parallax_diff_thresh_ = this->declare_parameter<double>("parallax_diff_thresh", 24.0);
    parallax_overlap_min_ = this->declare_parameter<double>("parallax_overlap_min", 0.08);
    max_grasp_width_m_ = this->declare_parameter<double>("max_grasp_width_m", 0.078);
    strict_grasp_width_gate_ = this->declare_parameter<bool>("strict_grasp_width_gate", false);
    coarse_max_object_width_m_ = this->declare_parameter<double>("coarse_max_object_width_m", 0.22);
    min_box_width_ratio_ = std::clamp(
        this->declare_parameter<double>("min_box_width_ratio", 0.015), 0.0, 0.2);
    max_box_width_ratio_ = std::clamp(
        this->declare_parameter<double>("max_box_width_ratio", 0.45), 0.1, 0.95);
    temporal_confirm_frames_ = std::max(
        1, static_cast<int>(this->declare_parameter<int>("temporal_confirm_frames", 2)));
    {
      umeonigiri_grasp::TemporalFilterConfig tcfg;
      tcfg.confirm_frames = temporal_confirm_frames_;
      temporal_filter_ = umeonigiri_grasp::TemporalLandmarkFilter(tcfg);
    }
    map_wall_exclude_margin_m_ = this->declare_parameter<double>("map_wall_exclude_margin_m", 0.12);
    horizontal_fov_rad_ = this->declare_parameter<double>("horizontal_fov_rad", 1.4338);
    floor_z_in_arm_base_ = this->declare_parameter<double>("floor_z_in_arm_base", 0.0);
    arm_geom_.z0 = this->declare_parameter<double>("arm_z0_m", 0.1310);
    arm_geom_.l1 = this->declare_parameter<double>("arm_l1_m", 0.2860);
    arm_geom_.l2 = this->declare_parameter<double>("arm_l2_m", 0.2805);
    arm_geom_.l3 = this->declare_parameter<double>("arm_l3_m", 0.1172);
    const auto arm_mount = this->declare_parameter<std::vector<double>>(
        "arm_mount_xyz", {0.0419, 0.0, 0.2481});
    if (arm_mount.size() >= 3) {
      arm_mount_xyz_ = {arm_mount[0], arm_mount[1], arm_mount[2]};
    }
    const auto cw_xyz = this->declare_parameter<std::vector<double>>(
        "camera_wrist_xyz", {-0.062, 0.0, 0.030});
    const auto cw_rpy = this->declare_parameter<std::vector<double>>(
        "camera_wrist_rpy", {0.0, -umeonigiri_grasp::kPi * 0.5, 0.0});
    if (cw_xyz.size() >= 3) {
      cam_mount_.xyz_wrist = {cw_xyz[0], cw_xyz[1], cw_xyz[2]};
    }
    if (cw_rpy.size() >= 3) {
      cam_mount_.rpy_wrist = {cw_rpy[0], cw_rpy[1], cw_rpy[2]};
    }

    det_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("/detections", 10);
    hud_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/detection_image", 5);
    compressed_hud_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/detection_image/compressed", 5);

    auto img_qos = rclcpp::SensorDataQoS();
    img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        image_topic,
        img_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {on_image(*msg);});

    if (mode_ != "vision") {
      yolo_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
          yolo_topic,
          10,
        [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(mtx_);
          latest_yolo_ = *msg;
          latest_yolo_time_ = std::chrono::steady_clock::now();
          has_yolo_ = true;
          });
    }

    js_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 20,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {on_joint_states(*msg);});

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 20,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(*msg);});

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos,
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {on_map(*msg);});

    // Timestamp-interpolated 3D TF (roll/pitch/yaw) avoids projection drift on uneven terrain.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    state_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/auto_grasp/state",
        10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        grasp_state_ = msg->data;
        });

    target_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/auto_grasp/active_target",
        10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        active_target_ = msg->data;
        });

    last_frame_tp_ = std::chrono::steady_clock::now();
    last_raw_hud_tp_ = last_frame_tp_;
    last_compressed_hud_tp_ = last_frame_tp_;
    RCLCPP_INFO(
        this->get_logger(),
        "C++ class-agnostic detector ready (mode=%s, parallax=%s, max_width=%.0fmm, wall_margin=%.0fmm)",
        mode_.c_str(),
        parallax_enabled_ ? "on" : "off",
        max_grasp_width_m_ * 1000.0,
        map_wall_exclude_margin_m_ * 1000.0);
  }

private:
  void on_joint_states(const sensor_msgs::msg::JointState & msg)
  {
    if (msg.name.size() < 4 || msg.position.size() < 4) {return;}
    umeonigiri_grasp::Joint4 q{};
    uint8_t found_mask = 0;
    const size_t n = std::min(msg.name.size(), msg.position.size());
    for (size_t i = 0; i < n; ++i) {
      // Skip wheel/steering/suspension-only /joint_states messages before arm name matching.
      if (msg.name[i].rfind("virtual_", 0) != 0) {continue;}
      if (!std::isfinite(msg.position[i])) {continue;}
      for (size_t j = 0; j < 4; ++j) {
        if (msg.name[i] == kArmJointNames[j]) {
          q[j] = msg.position[i];
          found_mask |= static_cast<uint8_t>(1U << j);
        }
      }
    }
    if (found_mask != 0x0FU) {return;}
    std::lock_guard<std::mutex> lk(mtx_);
    current_joints_ = q;
    has_joints_ = true;
  }

  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) ||
      !std::isfinite(q.z) || !std::isfinite(q.w))
    {
      return;
    }
    const double yaw = quat_to_yaw(q);
    if (!std::isfinite(yaw)) {return;}
    std::lock_guard<std::mutex> lk(mtx_);
    odom_pose_ = umeonigiri_grasp::BasePose2D{p.x, p.y, yaw};
    odom_pose_3d_ = BasePose3D{{p.x, p.y, p.z}, quat_to_mat3(q)};
    has_odom_ = true;
  }

  void on_map(const nav_msgs::msg::OccupancyGrid & msg)
  {
    auto grid = std::make_shared<umeonigiri_grasp::OccupancyGrid2D>();
    grid->width = static_cast<int>(msg.info.width);
    grid->height = static_cast<int>(msg.info.height);
    grid->resolution = static_cast<double>(msg.info.resolution);
    grid->origin_x = msg.info.origin.position.x;
    grid->origin_y = msg.info.origin.position.y;
    grid->origin_yaw = quat_to_yaw(msg.info.origin.orientation);
    grid->data = msg.data;
    if (!grid->valid()) {return;}
    std::lock_guard<std::mutex> lk(mtx_);
    map_grid_ = std::move(grid);
  }

  std::optional<BasePose3D> lookup_base_pose_3d(
    const builtin_interfaces::msg::Time & stamp) const
  {
    if (!tf_buffer_) {return std::nullopt;}
    const bool has_stamp = (stamp.sec != 0 || stamp.nanosec != 0);
    const auto query_time = has_stamp ? rclcpp::Time(stamp) : rclcpp::Time(0, 0, RCL_ROS_TIME);
    try {
      const auto tf = tf_buffer_->lookupTransform(
          "odom", "base_footprint", query_time, tf2::durationFromSec(0.0));
      return BasePose3D{
        {tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z},
        quat_to_mat3(tf.transform.rotation),
      };
    } catch (const tf2::TransformException &) {
      if (has_stamp) {
        try {
          const auto tf = tf_buffer_->lookupTransform(
              "odom", "base_footprint", tf2::TimePointZero);
          return BasePose3D{
            {tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z},
            quat_to_mat3(tf.transform.rotation),
          };
        } catch (const tf2::TransformException &) {}
      }
    }
    return std::nullopt;
  }

  std::optional<umeonigiri_grasp::BasePose2D> lookup_map_pose_2d(
    const builtin_interfaces::msg::Time & stamp) const
  {
    if (!tf_buffer_) {return std::nullopt;}
    const bool has_stamp = (stamp.sec != 0 || stamp.nanosec != 0);
    const auto query_time = has_stamp ? rclcpp::Time(stamp) : rclcpp::Time(0, 0, RCL_ROS_TIME);
    try {
      const auto tf = tf_buffer_->lookupTransform(
          "map", "base_footprint", query_time, tf2::durationFromSec(0.0));
      return umeonigiri_grasp::BasePose2D{
        tf.transform.translation.x,
        tf.transform.translation.y,
        quat_to_yaw(tf.transform.rotation),
      };
    } catch (const tf2::TransformException &) {
      if (has_stamp) {
        try {
          const auto tf = tf_buffer_->lookupTransform(
              "map", "base_footprint", tf2::TimePointZero);
          return umeonigiri_grasp::BasePose2D{
            tf.transform.translation.x,
            tf.transform.translation.y,
            quat_to_yaw(tf.transform.rotation),
          };
        } catch (const tf2::TransformException &) {}
      }
    }
    return std::nullopt;
  }

  // Computes 3D camera pose in odom frame (including rocker-bogie roll/pitch/z), or arm_base on benchtop.
  std::pair<umeonigiri_grasp::Vec3, umeonigiri_grasp::Mat3> compute_world_camera_pose(
    const umeonigiri_grasp::Joint4 & q,
    bool use_base_3d,
    const BasePose3D & base_3d) const noexcept
  {
    const auto [cam_arm, r_arm_opt] =
      umeonigiri_grasp::eye_in_hand_camera_pose(q, arm_geom_, cam_mount_);
    if (!use_base_3d) {
      return {cam_arm, r_arm_opt};
    }
    const umeonigiri_grasp::Vec3 cam_base{
      cam_arm[0] + arm_mount_xyz_[0],
      cam_arm[1] + arm_mount_xyz_[1],
      cam_arm[2] + arm_mount_xyz_[2],
    };
    const auto rot_cam = umeonigiri_grasp::mat3_vec(base_3d.rot, cam_base);
    const umeonigiri_grasp::Vec3 cam_w{
      base_3d.pos[0] + rot_cam[0],
      base_3d.pos[1] + rot_cam[1],
      base_3d.pos[2] + rot_cam[2],
    };
    const auto r_w_opt = umeonigiri_grasp::mat3_mul(base_3d.rot, r_arm_opt);
    return {cam_w, r_w_opt};
  }

  bool decode_to_bgr(const sensor_msgs::msg::Image & msg, cv::Mat & bgr_out)
  {
    constexpr uint32_t kMaxDim = static_cast<uint32_t>(std::numeric_limits<int>::max());
    if (msg.height == 0 || msg.width == 0 || msg.height > kMaxDim || msg.width > kMaxDim ||
      msg.data.empty())
    {
      return false;
    }
    const int h = static_cast<int>(msg.height);
    const int w = static_cast<int>(msg.width);
    auto has_valid_buffer = [&](uint64_t channels) -> bool {
        const uint64_t min_step = static_cast<uint64_t>(msg.width) * channels;
        const uint64_t step = static_cast<uint64_t>(msg.step);
        if (step < min_step) {return false;}
        const uint64_t required = static_cast<uint64_t>(msg.height) * step;
        return static_cast<uint64_t>(msg.data.size()) >= required;
      };
    if (msg.encoding == "bgr8") {
      if (!has_valid_buffer(3)) {return false;}
      // Zero-copy view avoids per-frame full-image clone when HUD drawing is skipped.
      bgr_out = cv::Mat(h, w, CV_8UC3, const_cast<uint8_t *>(msg.data.data()), msg.step);
      return true;
    }
    if (msg.encoding == "rgb8") {
      if (!has_valid_buffer(3)) {return false;}
      cv::Mat rgb(h, w, CV_8UC3, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(rgb, decode_bgr_buf_, cv::COLOR_RGB2BGR);
      bgr_out = decode_bgr_buf_;
      return true;
    }
    if (msg.encoding == "bgra8") {
      if (!has_valid_buffer(4)) {return false;}
      cv::Mat bgra(h, w, CV_8UC4, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(bgra, decode_bgr_buf_, cv::COLOR_BGRA2BGR);
      bgr_out = decode_bgr_buf_;
      return true;
    }
    if (msg.encoding == "rgba8") {
      if (!has_valid_buffer(4)) {return false;}
      cv::Mat rgba(h, w, CV_8UC4, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(rgba, decode_bgr_buf_, cv::COLOR_RGBA2BGR);
      bgr_out = decode_bgr_buf_;
      return true;
    }
    if (msg.encoding == "mono8") {
      if (!has_valid_buffer(1)) {return false;}
      cv::Mat mono(h, w, CV_8UC1, const_cast<uint8_t *>(msg.data.data()), msg.step);
      cv::cvtColor(mono, decode_bgr_buf_, cv::COLOR_GRAY2BGR);
      bgr_out = decode_bgr_buf_;
      return true;
    }
    return false;
  }

  static bool is_vision_active_state(const std::string & state)
  {
    return state.empty() || state.rfind("INIT", 0) == 0 ||
           state.rfind("SEARCHING", 0) == 0 || state.rfind("STOPPING", 0) == 0 ||
           state.rfind("BASE_ALIGN", 0) == 0 || state.rfind("BACKING_UP", 0) == 0 ||
           state.rfind("VISUAL_ALIGN", 0) == 0 || state.rfind("ACTIVE_PARALLAX", 0) == 0;
  }

  std::vector<umeonigiri_grasp::VisualLandmark> detect_structural_fast(
    const cv::Mat & bgr, double eff_min_area) const
  {
    // Single-pass downscale inside VisualLandmarkDetector avoids double-resizing
    // while preserving native-resolution ROI sub-pixel centroid refinement.
    return detector_.detect_structural_landmarks(
        bgr, eff_min_area, max_area_ratio_, self_mask_bottom_ratio_);
  }

  void on_image(const sensor_msgs::msg::Image & msg)
  {
    try {
      on_image_impl(msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "on_image exception: %s", e.what());
    }
  }

  void on_image_impl(const sensor_msgs::msg::Image & msg)
  {
    const auto now_tp = std::chrono::steady_clock::now();

    bool want_raw_hud = false;
    if (publish_hud_ && raw_hud_rate_hz_ > 0.0 && hud_pub_->get_subscription_count() > 0) {
      const double since_raw =
        std::chrono::duration<double>(now_tp - last_raw_hud_tp_).count();
      if (!has_raw_hud_ || since_raw >= (1.0 / raw_hud_rate_hz_)) {
        want_raw_hud = true;
      }
    }
    bool want_compressed_hud = false;
    if (publish_hud_ && compressed_hud_rate_hz_ > 0.0 &&
      compressed_hud_pub_->get_subscription_count() > 0)
    {
      const double since_last =
        std::chrono::duration<double>(now_tp - last_compressed_hud_tp_).count();
      if (!has_compressed_hud_ || since_last >= (1.0 / compressed_hud_rate_hz_)) {
        want_compressed_hud = true;
      }
    }

    const bool has_det_sub = det_pub_->get_subscription_count() > 0;
    if (!has_det_sub && !want_raw_hud && !want_compressed_hud) {
      det_published_once_ = false;
      return;
    }

    const double dt = std::chrono::duration<double>(now_tp - last_frame_tp_).count();
    last_frame_tp_ = now_tp;
    if (dt > 1e-3 && dt < 2.0) {
      fps_ema_ = 0.85 * fps_ema_ + 0.15 * (1.0 / dt);
    } else if (dt >= 1.0) {
      // Camera stall / long frame gap: drop stale temporal tracks and parallax reference.
      temporal_filter_.reset();
      ref_bgr_.release();
    }

    vision_msgs::msg::Detection2DArray yolo_copy;
    bool yolo_fresh = false;
    std::string state_copy;
    std::string target_copy;
    bool has_joints = false;
    umeonigiri_grasp::Joint4 joints{};
    bool has_odom = false;
    umeonigiri_grasp::BasePose2D odom{};
    BasePose3D base_3d{};
    std::shared_ptr<const umeonigiri_grasp::OccupancyGrid2D> map_grid;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      state_copy = grasp_state_;
      target_copy = active_target_;
      has_joints = has_joints_;
      joints = current_joints_;
      has_odom = has_odom_;
      odom = odom_pose_;
      base_3d = odom_pose_3d_;
      map_grid = map_grid_;
      if (has_yolo_) {
        const double age = std::chrono::duration<double>(now_tp - latest_yolo_time_).count();
        if (age <= yolo_stale_sec_) {
          yolo_copy = latest_yolo_;
          yolo_fresh = true;
        }
      }
    }

    const bool vision_active = is_vision_active_state(state_copy);
    if (!vision_active && !want_raw_hud && !want_compressed_hud) {
      return;
    }

    // Throttle stationary SEARCHING/INIT frames when no live HUD viewer is
    // actively subscribed; keep full camera cadence while a live viewer is open.
    const bool idle_state =
      state_copy.empty() || state_copy.rfind("INIT", 0) == 0 ||
      state_copy.rfind("SEARCHING", 0) == 0;
    if (vision_active && idle_state && has_odom && has_joints &&
      !want_raw_hud && !want_compressed_hud)
    {
      const double d_pos = std::hypot(odom.x - last_idle_odom_.x, odom.y - last_idle_odom_.y);
      const double d_yaw = std::abs(umeonigiri_grasp::wrap_angle_pi(odom.yaw -
          last_idle_odom_.yaw));
      double d_joint = 0.0;
      for (size_t i = 0; i < 4; ++i) {
        d_joint = std::max(d_joint, std::abs(joints[i] - last_idle_joints_[i]));
      }
      const double min_idle_period = 1.0 / std::max(0.5, idle_detect_rate_hz_);
      const double since_proc =
        std::chrono::duration<double>(now_tp - last_idle_proc_tp_).count();
      if (has_idle_proc_ && d_pos < 0.002 && d_yaw < 0.004 && d_joint < 0.001 &&
        since_proc < min_idle_period)
      {
        return;
      }
      last_idle_odom_ = odom;
      last_idle_joints_ = joints;
      last_idle_proc_tp_ = now_tp;
      has_idle_proc_ = true;
    } else {
      has_idle_proc_ = false;
    }

    cv::Mat bgr;
    if (!decode_to_bgr(msg, bgr)) {
      return;
    }

    std::vector<umeonigiri_grasp::VisualLandmark> landmarks;
    std::vector<double> landmark_thetas;
    std::string active_mode_tag = "IDLE";

    if (vision_active) {
      const umeonigiri_grasp::CameraIntrinsics intr{bgr.cols, bgr.rows, horizontal_fov_rad_};
      const bool in_visual_align = (state_copy.rfind("VISUAL_ALIGN", 0) == 0);

      // Update ground-plane homography parallax evidence only during SEARCHING / ACTIVE_PARALLAX
      // when optical axis looks downward and rotation between keyframes is small (< 15 deg).
      umeonigiri_grasp::ParallaxEvidence parallax_ev;
      const bool allow_parallax = parallax_enabled_ && has_joints && !in_visual_align &&
        (state_copy.rfind("SEARCHING", 0) == 0 || state_copy.rfind("ACTIVE_PARALLAX", 0) == 0);
      bool has_base_3d = has_odom;
      if (auto tf_base_3d = lookup_base_pose_3d(msg.header.stamp); tf_base_3d.has_value()) {
        base_3d = *tf_base_3d;
        has_base_3d = true;
      }
      std::optional<umeonigiri_grasp::BasePose2D> map_pose;
      if (map_grid) {
        map_pose = lookup_map_pose_2d(msg.header.stamp);
      }

      if (!allow_parallax) {
        ref_bgr_.release();
      } else {
        const auto [cam_w, r_w_opt] = compute_world_camera_pose(joints, has_base_3d, base_3d);
        const double plane_z = has_base_3d ? 0.0 : floor_z_in_arm_base_;
        // Require downward optical axis so floor homography is well-conditioned.
        if (r_w_opt[2][2] < -0.35) {
          if (!ref_bgr_.empty() && ref_bgr_.size() == bgr.size()) {
            const double baseline = std::hypot(
                cam_w[0] - ref_cam_pos_[0],
                std::hypot(cam_w[1] - ref_cam_pos_[1], cam_w[2] - ref_cam_pos_[2]));
            // Cosine of optical-axis tilt change between ref and current frame.
            const double cos_tilt =
              ref_r_opt_[0][2] * r_w_opt[0][2] +
              ref_r_opt_[1][2] * r_w_opt[1][2] +
              ref_r_opt_[2][2] * r_w_opt[2][2];
            if (cos_tilt < 0.96 || baseline > 0.35) {
              ref_bgr_ = bgr.clone();
              ref_cam_pos_ = cam_w;
              ref_r_opt_ = r_w_opt;
            } else if (baseline >= parallax_min_baseline_m_) {
              auto h_mat = umeonigiri_grasp::compute_ground_plane_homography(
                  ref_cam_pos_, ref_r_opt_, cam_w, r_w_opt, plane_z, intr);
              if (h_mat.has_value()) {
                parallax_ev = umeonigiri_grasp::compute_parallax_evidence(
                    ref_bgr_, bgr, *h_mat, baseline, self_mask_bottom_ratio_,
                    parallax_diff_thresh_);
              }
              if (baseline >= 0.16) {
                ref_bgr_ = bgr.clone();
                ref_cam_pos_ = cam_w;
                ref_r_opt_ = r_w_opt;
              }
            }
          } else {
            ref_bgr_ = bgr.clone();
            ref_cam_pos_ = cam_w;
            ref_r_opt_ = r_w_opt;
          }
        }
      }

      std::vector<umeonigiri_grasp::VisualLandmark> yolo_lms;
      const bool has_fresh_yolo =
        (mode_ != "vision" && yolo_fresh && !yolo_copy.detections.empty());
      if (has_fresh_yolo) {
        yolo_lms.reserve(yolo_copy.detections.size());
        for (const auto & ydet : yolo_copy.detections) {
          if (ydet.results.empty()) {continue;}
          if (umeonigiri_grasp::VisualLandmarkDetector::is_in_bottom_exclusion(
                  ydet.bbox.center.position.y, bgr.rows, self_mask_bottom_ratio_))
          {
            continue;
          }
          const auto & hyp = ydet.results[0].hypothesis;
          const std::string lbl = ydet.id.empty() ? hyp.class_id : ydet.id;
          auto refined = detector_.refine_yolo_box(
              bgr, lbl, hyp.class_id, hyp.score,
              ydet.bbox.center.position.x, ydet.bbox.center.position.y,
              ydet.bbox.size_x, ydet.bbox.size_y);
          if (umeonigiri_grasp::VisualLandmarkDetector::is_in_bottom_exclusion(
                  refined.cy, bgr.rows, self_mask_bottom_ratio_))
          {
            continue;
          }
          yolo_lms.push_back(std::move(refined));
        }
      }

      const double res_scale = std::max(1.0, static_cast<double>(bgr.cols) / 640.0);
      const double eff_min_area = min_area_px_ * res_scale * res_scale;
      const double eff_roi_radius = overhead_roi_radius_px_ * res_scale;

      if (in_visual_align && overhead_roi_lock_) {
        if (auto center_lm = detector_.detect_overhead_center_landmark(
                bgr, eff_roi_radius, eff_min_area, max_area_ratio_, self_mask_bottom_ratio_))
        {
          landmarks.push_back(std::move(*center_lm));
        }
        if (!yolo_lms.empty()) {
          landmarks = umeonigiri_grasp::VisualLandmarkDetector::fuse_yolo_and_structural(
              landmarks, yolo_lms);
        }
        active_mode_tag = yolo_lms.empty() ? "IBVS-ROI" : "YOLO+IBVS-ROI";
      } else if (mode_ == "vision") {
        landmarks = detect_structural_fast(bgr, eff_min_area);
        active_mode_tag = parallax_ev.active ? "PARALLAX+STRUCT" : "VISION-STRUCT";
      } else if (mode_ == "yolo_or_vision") {
        const auto struct_lms = detect_structural_fast(bgr, eff_min_area);
        landmarks = umeonigiri_grasp::VisualLandmarkDetector::fuse_yolo_and_structural(
            yolo_lms, struct_lms);
        active_mode_tag = parallax_ev.active ? "PARALLAX+FUSED" :
          (yolo_lms.empty() ? "VISION-STRUCT" : "YOLO+STRUCT");
      } else {
        landmarks = std::move(yolo_lms);
        active_mode_tag = "YOLO-STRICT";
      }

      // Update online adaptive floor Lab model every 5th active frame (floor color is quasi-static).
      if (!in_visual_align && (!floor_model_.ready() || (++floor_update_tick_ % 5) == 0)) {
        floor_model_.update(bgr, parallax_ev, self_mask_bottom_ratio_);
      }

      // Filter candidates via coarse size guard, non-destructive parallax boost,
      // /map wall exclusion, closest-to-robot prioritization, and temporal confirmation.
      struct RankedCandidate
      {
        umeonigiri_grasp::VisualLandmark lm;
        double priority_dist = 0.0;
      };
      std::vector<RankedCandidate> ranked;
      ranked.reserve(landmarks.size());

      const auto [cam_arm, r_arm_opt] = has_joints ?
        umeonigiri_grasp::eye_in_hand_camera_pose(joints, arm_geom_, cam_mount_) :
        std::make_pair(umeonigiri_grasp::Vec3{}, umeonigiri_grasp::Mat3{});
      const double plane_z_arm = has_base_3d ? (-arm_mount_xyz_[2] +
        0.042) : (floor_z_in_arm_base_ + 0.042);
      const double img_w_d = std::max(1.0, static_cast<double>(bgr.cols));
      const double img_cx = (img_w_d - 1.0) * 0.5;
      const double img_cy = (static_cast<double>(bgr.rows) - 1.0) * 0.5;

      for (auto & lm : landmarks) {
        // 0. Coarse normalized-width guard drops point noise and huge floor/wall blobs
        // without rejecting tall objects (e.g. upright bottles) enlarged by perspective.
        const double max_dim_ratio = std::max(lm.width, lm.height) / img_w_d;
        const double min_dim_ratio = std::min(lm.width, lm.height) / img_w_d;
        if (!in_visual_align) {
          if (max_dim_ratio < min_box_width_ratio_ || min_dim_ratio > max_box_width_ratio_) {
            continue;
          }
        }

        // 1. Homography parallax: boost 3D objects; only hard-reject when explicitly enabled
        // so flat trash (paper scraps, bottle caps) is never dropped during driving.
        if (parallax_ev.active && !in_visual_align) {
          const double ov = umeonigiri_grasp::parallax_box_overlap_ratio(
              parallax_ev, lm.cx, lm.cy, lm.width, lm.height);
          if (parallax_hard_gate_ && ov >= 0.0 && ov < parallax_overlap_min_) {
            continue;
          }
          if (ov >= parallax_overlap_min_) {
            lm.score = std::min(0.99, lm.score + 0.08);
          }
        }
        if (!in_visual_align && floor_model_.ready()) {
          const double dev = floor_model_.box_floor_deviation(bgr, lm.cx, lm.cy, lm.width,
              lm.height);
          if (dev >= 2.2) {
            lm.score = std::min(0.99, lm.score + 0.05);
          }
        }

        double priority_dist = std::hypot(lm.cx - img_cx, lm.cy - img_cy);
        if (has_joints) {
          auto arm_pt = umeonigiri_grasp::pixel_to_base_3d(
              lm.cx, lm.cy, plane_z_arm, cam_arm, r_arm_opt, intr, 0.05, 2.5);
          if (arm_pt.has_value()) {
            const double bx = (*arm_pt)[0] + arm_mount_xyz_[0];
            const double by = (*arm_pt)[1] + arm_mount_xyz_[1];
            // Prioritize the object closest to the robot base (current position).
            priority_dist = std::hypot(bx, by);
            // 2. /map wall exclusion rejects walls and fixed structures.
            if (map_grid && map_pose.has_value() && !in_visual_align) {
              const double c = std::cos(map_pose->yaw);
              const double s = std::sin(map_pose->yaw);
              const double mx = map_pose->x + c * bx - s * by;
              const double my = map_pose->y + s * bx + c * by;
              if (umeonigiri_grasp::is_point_near_map_wall(
                      *map_grid, mx, my, map_wall_exclude_margin_m_))
              {
                continue;
              }
            }
          }
        }

        ranked.push_back(RankedCandidate{std::move(lm), priority_dist});
      }

      std::sort(
          ranked.begin(), ranked.end(),
        [](const RankedCandidate & a, const RankedCandidate & b) {
          return a.priority_dist < b.priority_dist;
          });

      std::vector<umeonigiri_grasp::VisualLandmark> filtered;
      filtered.reserve(ranked.size());
      for (auto & item : ranked) {
        filtered.push_back(std::move(item.lm));
      }

      // Temporal confirmation suppresses single-frame driving false positives while
      // passing through low-latency smoothed centroids during VISUAL_ALIGN IBVS.
      const bool require_confirm =
        !in_visual_align && (state_copy.rfind("SEARCHING", 0) == 0);
      landmarks = temporal_filter_.update(filtered, require_confirm, dt);

      // Compute detailed Lab grasp geometry only when needed (VISUAL_ALIGN, strict width gate,
      // or top-1 priority target) to avoid O(N) full-res Lab segmentation per frame.
      std::vector<umeonigiri_grasp::VisualLandmark> final_lms;
      final_lms.reserve(landmarks.size());
      landmark_thetas.reserve(landmarks.size());
      const double width_gate = in_visual_align ?
        max_grasp_width_m_ :
        (strict_grasp_width_gate_ ? (max_grasp_width_m_ * 1.45) : coarse_max_object_width_m_);
      for (size_t idx = 0; idx < landmarks.size(); ++idx) {
        auto & lm = landmarks[idx];
        double grasp_theta = 0.0;
        const bool run_grasp_geom = has_joints &&
          (in_visual_align || strict_grasp_width_gate_ || idx == 0);
        if (run_grasp_geom) {
          const auto geom = umeonigiri_grasp::extract_class_agnostic_grasp_geometry(
              bgr, lm.cx, lm.cy, lm.width, lm.height,
              cam_arm, r_arm_opt, plane_z_arm, intr, width_gate);
          if (geom.valid) {
            if (!in_visual_align && !geom.graspable && geom.short_width_m > width_gate) {
              continue;
            }
            // Apply Lab-segmented sub-pixel centroid refinement during VISUAL_ALIGN IBVS.
            if (in_visual_align &&
              std::abs(geom.cx - lm.cx) <= 0.25 * std::max(12.0, lm.width) &&
              std::abs(geom.cy - lm.cy) <= 0.25 * std::max(12.0, lm.height))
            {
              lm.cx = geom.cx;
              lm.cy = geom.cy;
              lm.refined_subpixel = true;
            }
            grasp_theta = geom.grasp_yaw_rad;
          }
        }
        final_lms.push_back(std::move(lm));
        landmark_thetas.push_back(grasp_theta);
      }
      landmarks = std::move(final_lms);

      if (!has_det_sub) {
        det_published_once_ = false;
      } else {
        // Suppress consecutive empty publishes; always emit first frame and non-empty->empty transitions
        // so downstream stability gates reset promptly without waking subscribers on every idle frame.
        const bool is_empty = landmarks.empty();
        if (!is_empty || !det_published_once_ || !last_det_empty_) {
          vision_msgs::msg::Detection2DArray out;
          out.header = msg.header;
          out.detections.reserve(landmarks.size());
          for (size_t i = 0; i < landmarks.size(); ++i) {
            const auto & lm = landmarks[i];
            vision_msgs::msg::Detection2D det;
            det.header = msg.header;
            det.id = lm.label;
            det.bbox.center.position.x = lm.cx;
            det.bbox.center.position.y = lm.cy;
            det.bbox.center.theta = landmark_thetas[i];
            det.bbox.size_x = lm.width;
            det.bbox.size_y = lm.height;
            vision_msgs::msg::ObjectHypothesisWithPose hyp;
            hyp.hypothesis.class_id = lm.class_id;
            hyp.hypothesis.score = lm.score;
            det.results.push_back(hyp);
            out.detections.push_back(std::move(det));
          }

          det_pub_->publish(out);
          det_published_once_ = true;
          last_det_empty_ = is_empty;
        }
      }
    }

    if (want_raw_hud || want_compressed_hud) {
      if (msg.encoding == "bgr8") {
        bgr.copyTo(hud_bgr_buf_);
      }
      cv::Mat & hud_target = (msg.encoding == "bgr8") ? hud_bgr_buf_ : decode_bgr_buf_;
      detector_.draw_hud(
          hud_target, landmarks, active_mode_tag, state_copy, target_copy,
          fps_ema_, self_mask_bottom_ratio_);
      if (want_raw_hud) {
        sensor_msgs::msg::Image hud_msg;
        hud_msg.header = msg.header;
        hud_msg.height = static_cast<uint32_t>(hud_target.rows);
        hud_msg.width = static_cast<uint32_t>(hud_target.cols);
        hud_msg.encoding = "bgr8";
        hud_msg.is_bigendian = 0;
        hud_msg.step = static_cast<uint32_t>(hud_target.cols * 3);
        const size_t nbytes = static_cast<size_t>(hud_target.rows) * hud_msg.step;
        hud_msg.data.resize(nbytes);
        if (hud_target.isContinuous()) {
          std::memcpy(hud_msg.data.data(), hud_target.data, nbytes);
        } else {
          for (int r = 0; r < hud_target.rows; ++r) {
            std::memcpy(
                hud_msg.data.data() + static_cast<size_t>(r) * hud_msg.step,
                hud_target.ptr(r), hud_msg.step);
          }
        }
        hud_pub_->publish(hud_msg);
        last_raw_hud_tp_ = now_tp;
        has_raw_hud_ = true;
      }
      if (want_compressed_hud) {
        const cv::Mat * encode_src = &hud_target;
        if (hud_target.cols > 640) {
          const int sh = std::max(1,
              static_cast<int>(std::lround(hud_target.rows * (640.0 / hud_target.cols))));
          cv::resize(hud_target, hud_small_buf_, cv::Size(640, sh), 0.0, 0.0, cv::INTER_AREA);
          encode_src = &hud_small_buf_;
        }
        sensor_msgs::msg::CompressedImage cmsg;
        cmsg.header = msg.header;
        cmsg.format = "jpeg";
        if (jpeg_encode_params_.empty()) {
          jpeg_encode_params_ = {
            cv::IMWRITE_JPEG_QUALITY, std::clamp(compressed_hud_jpeg_quality_, 10, 95)};
        }
        if (cv::imencode(".jpg", *encode_src, cmsg.data, jpeg_encode_params_)) {
          compressed_hud_pub_->publish(cmsg);
          last_compressed_hud_tp_ = now_tp;
          has_compressed_hud_ = true;
        }
      }
    }
  }

  umeonigiri_grasp::VisualLandmarkDetector detector_;
  umeonigiri_grasp::OnlineFloorModel floor_model_;
  umeonigiri_grasp::TemporalLandmarkFilter temporal_filter_;
  umeonigiri_grasp::ArmGeometry arm_geom_;
  umeonigiri_grasp::EyeInHandMount cam_mount_;
  umeonigiri_grasp::Vec3 arm_mount_xyz_{0.0419, 0.0, 0.2481};

  std::string mode_;
  double min_area_px_ = 180.0;
  double max_area_ratio_ = 0.25;
  double yolo_stale_sec_ = 0.45;
  bool overhead_roi_lock_ = true;
  double overhead_roi_radius_px_ = 180.0;
  double self_mask_bottom_ratio_ = 0.30;
  bool publish_hud_ = true;
  double raw_hud_rate_hz_ = 3.0;
  double idle_detect_rate_hz_ = 2.0;
  double compressed_hud_rate_hz_ = 2.0;
  int compressed_hud_jpeg_quality_ = 75;

  bool parallax_enabled_ = true;
  bool parallax_hard_gate_ = false;
  double parallax_min_baseline_m_ = 0.025;
  double parallax_diff_thresh_ = 24.0;
  double parallax_overlap_min_ = 0.08;
  double max_grasp_width_m_ = 0.078;
  bool strict_grasp_width_gate_ = false;
  double coarse_max_object_width_m_ = 0.22;
  double min_box_width_ratio_ = 0.015;
  double max_box_width_ratio_ = 0.45;
  int temporal_confirm_frames_ = 2;
  double map_wall_exclude_margin_m_ = 0.12;
  double horizontal_fov_rad_ = 1.4338;
  double floor_z_in_arm_base_ = 0.0;

  cv::Mat ref_bgr_;
  umeonigiri_grasp::Vec3 ref_cam_pos_{};
  umeonigiri_grasp::Mat3 ref_r_opt_{};

  std::mutex mtx_;
  vision_msgs::msg::Detection2DArray latest_yolo_;
  std::chrono::steady_clock::time_point latest_yolo_time_;
  bool has_yolo_ = false;
  std::string grasp_state_ = "INIT";
  std::string active_target_;
  umeonigiri_grasp::Joint4 current_joints_{};
  bool has_joints_ = false;
  umeonigiri_grasp::BasePose2D odom_pose_{};
  BasePose3D odom_pose_3d_{};
  bool has_odom_ = false;
  std::shared_ptr<const umeonigiri_grasp::OccupancyGrid2D> map_grid_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  std::chrono::steady_clock::time_point last_frame_tp_;
  std::chrono::steady_clock::time_point last_raw_hud_tp_;
  bool has_raw_hud_ = false;
  std::chrono::steady_clock::time_point last_compressed_hud_tp_;
  bool has_compressed_hud_ = false;
  uint64_t floor_update_tick_ = 0;
  bool has_idle_proc_ = false;
  umeonigiri_grasp::BasePose2D last_idle_odom_{};
  umeonigiri_grasp::Joint4 last_idle_joints_{};
  std::chrono::steady_clock::time_point last_idle_proc_tp_{};
  double fps_ema_ = 30.0;
  bool det_published_once_ = false;
  bool last_det_empty_ = false;
  cv::Mat decode_bgr_buf_;
  cv::Mat hud_bgr_buf_;
  cv::Mat hud_small_buf_;
  std::vector<int> jpeg_encode_params_;

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr det_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr hud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_hud_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr yolo_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr target_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  cv::setNumThreads(1);
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SimTargetDetectorNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("sim_target_detector"), "Unhandled exception: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
