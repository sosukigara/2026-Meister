#ifndef UMEONIGIRI_MOVEIT_CONFIG__GRASP_CORE_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__GRASP_CORE_HPP_

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "umeonigiri_moveit_config/arm_ik_4dof.hpp"
#include "umeonigiri_moveit_config/eye_in_hand_kinematics.hpp"

namespace umeonigiri_grasp
{

inline std::string to_lower_trim(const std::string & s)
{
  size_t b = 0;
  while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) {
    ++b;
  }
  size_t e = s.size();
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) {
    --e;
  }
  std::string out;
  out.reserve(e - b);
  for (size_t i = b; i < e; ++i) {
    out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(s[i]))));
  }
  return out;
}

inline std::string normalize_landmark_label_key(const std::string & s)
{
  std::string key = to_lower_trim(s);
  const size_t hash = key.rfind('#');
  if (hash != std::string::npos && hash > 0 && hash + 1 < key.size()) {
    bool numeric_suffix = true;
    for (size_t i = hash + 1; i < key.size(); ++i) {
      if (!std::isdigit(static_cast<unsigned char>(key[i]))) {
        numeric_suffix = false;
        break;
      }
    }
    if (numeric_suffix) {
      return to_lower_trim(key.substr(0, hash));
    }
  }
  return key;
}

inline double resolve_target_grasp_z(const std::string & label, double default_z = 0.042)
{
  // Apply class height deltas relative to default_z so both benchtop (z > 0) and
  // mobile-chassis (z < 0 in virtual_arm_base_link) frames stay grounded on the floor.
  const std::string key = normalize_landmark_label_key(label);
  if (key == "bottle" || key == "cup") {
    return default_z + 0.006;
  }
  if (key == "book" || key == "cell phone" || key == "remote") {
    return default_z - 0.010;
  }
  return default_z;
}

struct DetectionItem
{
  std::string label;
  std::string class_id;
  double score = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double width = 0.0;
  double height = 0.0;
  double theta = 0.0;  // Optimal gripper-opening axis yaw [rad] from minAreaRect (0 if unset)
};

struct CameraConfig
{
  int width = 1920;
  int height = 1080;
  double hfov_rad = 1.4338;
  bool eye_in_hand = true;
  Vec3 wrist_xyz = {-0.062, 0.0, 0.030};
  Vec3 wrist_rpy = {0.0, -kPi * 0.5, 0.0};
  Vec3 static_xyz = {0.10, 0.0, 0.32};
  double static_pitch_rad = 0.45;

  CameraIntrinsics to_intrinsics() const noexcept
  {
    return CameraIntrinsics{width, height, hfov_rad};
  }
  EyeInHandMount to_mount() const noexcept
  {
    return EyeInHandMount{wrist_xyz, wrist_rpy};
  }
};

struct GraspConfig
{
  double grasp_plane_z = 0.042;
  double approach_height_m = 0.12;
  double inspect_height_m = 0.16;
  double fine_inspect_height_m = 0.075;
  double lift_height_m = 0.17;
  bool two_stage_ibvs = true;
  bool active_parallax_enabled = false;
  int max_grasp_retries = 1;
  double gripper_empty_threshold_m = 0.004;
  double tip_pitch_rad = kPi;
  bool strict_vertical_pitch = false;
  double pitch_search_deg = 0.0;
  // r in [0.18, 0.36] m keeps 4-DOF arm within provisional reachable workspace.
  double workspace_min_r = 0.18;
  double workspace_max_r = 0.36;
  double gripper_open_m = 0.04;
  double gripper_close_m = 0.0;
  bool visual_align_enabled = true;
  double align_tolerance_m = 0.0003;
  double align_pixel_tolerance_px = 1.5;
  double ibvs_gain = 0.85;
  int max_align_iters = 6;
  double align_settle_sec = 0.12;
  double picked_exclusion_radius_m = 0.045;
  int mission_target_count = 3;
  Joint4 look_floor_joints = {0.0, -0.05, 1.80, 1.30};
  Joint4 drop_joints = {1.5708, 0.0998, 2.0710, 0.9708};
  Joint4 stow_joints = {0.0, -0.75, 1.25, 0.90};
};

struct GraspPlan
{
  Vec3 target_xyz{};
  Vec3 pre_grasp_xyz{};
  Vec3 lift_xyz{};
  Joint4 pre_grasp_joints{};
  Joint4 grasp_joints{};
  Joint4 lift_joints{};
  Joint4 drop_joints{};
  Joint4 stow_joints{};
  std::optional<Vec3> inspect_xyz;
  std::optional<Joint4> inspect_joints;
};

class StabilityGate {
public:
  StabilityGate(int required_frames = 2, double max_pixel_jump = 35.0)
  : required_frames_(std::max(1, required_frames)),
    max_pixel_jump_((std::isfinite(max_pixel_jump) && max_pixel_jump >= 0.0) ?
      max_pixel_jump : 35.0) {}

  void reset() noexcept
  {
    count_ = 0;
    last_label_.clear();
  }

  std::pair<bool, int> update(const std::optional<DetectionItem> & item)
  {
    if (!item.has_value() || !std::isfinite(item->cx) || !std::isfinite(item->cy)) {
      reset();
      return {false, 0};
    }
    if (count_ > 0 && item->label == last_label_) {
      const double dist = std::hypot(item->cx - last_cx_, item->cy - last_cy_);
      count_ = (dist <= max_pixel_jump_) ? (count_ + 1) : 1;
    } else {
      count_ = 1;
    }
    last_label_ = item->label;
    last_cx_ = item->cx;
    last_cy_ = item->cy;
    return {count_ >= required_frames_, count_};
  }

private:
  int required_frames_;
  double max_pixel_jump_;
  int count_ = 0;
  std::string last_label_;
  double last_cx_ = 0.0;
  double last_cy_ = 0.0;
};

class JointStateInterpolator {
public:
  explicit JointStateInterpolator(size_t max_samples = 256)
  : max_samples_(std::max<size_t>(1, max_samples)) {}

  void push(double stamp_sec, const Joint4 & joints)
  {
    if (!std::isfinite(stamp_sec) ||
      !std::isfinite(joints[0]) || !std::isfinite(joints[1]) ||
      !std::isfinite(joints[2]) || !std::isfinite(joints[3]))
    {
      return;
    }
    if (!stamps_.empty() && stamp_sec < stamps_.back()) {
      stamps_.clear();
      joints_.clear();
    }
    if (stamps_.size() >= max_samples_) {
      stamps_.pop_front();
      joints_.pop_front();
    }
    stamps_.push_back(stamp_sec);
    joints_.push_back(joints);
  }

  Joint4 lookup(double stamp_sec, const Joint4 & fallback, double max_extrap_sec = 0.15) const
  {
    const size_t n = stamps_.size();
    if (n == 0 || !std::isfinite(stamp_sec)) {return fallback;}
    if (n == 1 || stamp_sec <= 0.0) {return joints_.back();}
    const double safe_extrap =
      (std::isfinite(max_extrap_sec) && max_extrap_sec >= 0.0) ? max_extrap_sec : 0.15;
    if (stamp_sec >= stamps_.back()) {
      return ((stamp_sec - stamps_.back()) <= safe_extrap) ? joints_.back() : fallback;
    }
    if (stamp_sec <= stamps_.front()) {return joints_.front();}

    // Fast O(1) tail scan for recent detection timestamps.
    size_t idx = n - 1;
    const size_t tail_floor = (n > 8) ? (n - 8) : 0;
    while (idx > tail_floor && stamps_[idx - 1] > stamp_sec) {
      --idx;
    }
    if (idx == tail_floor && stamps_[idx] > stamp_sec) {
      auto it = std::upper_bound(stamps_.begin(), stamps_.end(), stamp_sec);
      idx = static_cast<size_t>(std::distance(stamps_.begin(), it));
    }
    if (idx == 0) {return joints_.front();}
    const double t0 = stamps_[idx - 1];
    const double t1 = stamps_[idx];
    const double dt = t1 - t0;
    if (dt <= 1e-9) {return joints_[idx];}
    const double alpha = (stamp_sec - t0) / dt;
    const Joint4 & q0 = joints_[idx - 1];
    const Joint4 & q1 = joints_[idx];
    return Joint4{
      q0[0] + alpha * (q1[0] - q0[0]),
      q0[1] + alpha * (q1[1] - q0[1]),
      q0[2] + alpha * (q1[2] - q0[2]),
      q0[3] + alpha * (q1[3] - q0[3]),
    };
  }

  bool is_stationary(double window_sec = 0.08, double max_delta_rad = 0.005) const
  {
    if (stamps_.size() < 2 || !std::isfinite(window_sec) || !std::isfinite(max_delta_rad) ||
      window_sec < 0.0 || max_delta_rad < 0.0)
    {
      return false;
    }
    const double latest_t = stamps_.back();
    if (latest_t - stamps_.front() < window_sec) {return false;}
    Joint4 q_min = joints_.back();
    Joint4 q_max = joints_.back();
    for (size_t i = stamps_.size() - 1; i > 0; --i) {
      const size_t idx = i - 1;
      const Joint4 & q = joints_[idx];
      for (int j = 0; j < 4; ++j) {
        if (q[j] < q_min[j]) {q_min[j] = q[j];}
        if (q[j] > q_max[j]) {q_max[j] = q[j];}
        if (q_max[j] - q_min[j] > max_delta_rad) {return false;}
      }
      if (latest_t - stamps_[idx] >= window_sec) {
        return true;
      }
    }
    return false;
  }

private:
  size_t max_samples_;
  std::deque<double> stamps_;
  std::deque<Joint4> joints_;
};

class TargetPoseEstimator {
public:
  TargetPoseEstimator(
    size_t window_size = 12, double huber_delta_m = 0.001, double outlier_gate_m = 0.045)
  : window_size_(std::max<size_t>(1, window_size)),
    huber_delta_m_((std::isfinite(huber_delta_m) && huber_delta_m > 1e-6) ? huber_delta_m : 0.001),
    outlier_gate_sq_((std::isfinite(outlier_gate_m) && outlier_gate_m > 0.0) ?
      (outlier_gate_m * outlier_gate_m) : (0.045 * 0.045)) {}

  void clear(const std::optional<std::string> & label = std::nullopt)
  {
    if (!label.has_value()) {
      samples_.clear();
    } else {
      samples_.erase(to_lower_trim(*label));
    }
  }

  Vec3 add_observation(const std::string & label, const Vec3 & xyz, double weight = 1.0)
  {
    const std::string key = to_lower_trim(label);
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
      auto it = samples_.find(key);
      return (it != samples_.end() && !it->second.empty()) ? estimate_buffer(it->second) : Vec3{};
    }
    auto & buf = samples_[key];
    if (buf.size() >= 3) {
      const Vec3 cur = estimate_buffer(buf);
      const double dx = xyz[0] - cur[0];
      const double dy = xyz[1] - cur[1];
      if ((dx * dx + dy * dy) > outlier_gate_sq_) {
        return cur;
      }
    }
    if (buf.size() >= window_size_) {
      buf.pop_front();
    }
    const double safe_w = (std::isfinite(weight) && weight > 0.0) ? std::max(1e-3, weight) : 1.0;
    buf.push_back(Sample{xyz[0], xyz[1], xyz[2], safe_w});
    return estimate_buffer(buf);
  }

  std::optional<Vec3> estimate(const std::string & label) const
  {
    const std::string key = to_lower_trim(label);
    auto it = samples_.find(key);
    if (it == samples_.end() || it->second.empty()) {
      return std::nullopt;
    }
    return estimate_buffer(it->second);
  }

private:
  struct Sample
  {
    double x, y, z, w;
  };

  Vec3 estimate_buffer(const std::deque<Sample> & buf) const noexcept
  {
    if (buf.empty()) {return Vec3{};}
    double wx = 0.0, wy = 0.0, wz = 0.0, wsum = 0.0;
    for (const auto & s : buf) {
      wx += s.x * s.w;
      wy += s.y * s.w;
      wz += s.z * s.w;
      wsum += s.w;
    }
    if (wsum <= 1e-12) {
      return Vec3{buf.back().x, buf.back().y, buf.back().z};
    }
    double ex = wx / wsum;
    double ey = wy / wsum;
    double ez = wz / wsum;

    // Huber-IRLS with early convergence exit for sub-millimeter outlier-resistant fusion.
    const double delta_sq = huber_delta_m_ * huber_delta_m_;
    for (int iter = 0; iter < 5; ++iter) {
      double nx = 0.0, ny = 0.0, nz = 0.0, nw = 0.0;
      for (const auto & s : buf) {
        const double dx = s.x - ex;
        const double dy = s.y - ey;
        const double r_sq = dx * dx + dy * dy;
        const double hw = (r_sq <= delta_sq) ? 1.0 : (huber_delta_m_ / std::sqrt(r_sq));
        const double eff = s.w * hw;
        nx += s.x * eff;
        ny += s.y * eff;
        nz += s.z * eff;
        nw += eff;
      }
      if (nw <= 1e-12) {break;}
      const double next_x = nx / nw;
      const double next_y = ny / nw;
      const double next_z = nz / nw;
      const double step_sq = (next_x - ex) * (next_x - ex) + (next_y - ey) * (next_y - ey);
      ex = next_x;
      ey = next_y;
      ez = next_z;
      if (step_sq < 1e-12) {break;}
    }
    return Vec3{ex, ey, ez};
  }

  size_t window_size_;
  double huber_delta_m_;
  double outlier_gate_sq_;
  std::unordered_map<std::string, std::deque<Sample>> samples_;
};

// Spatial target tracker for color-agnostic grasping: associates detections by 3D XY
// proximity rather than unique color-coded names, so multiple objects of the same class
// (e.g., three "bottle" or "visual_object" detections) are tracked and picked cleanly.
class SpatialTargetTracker {
public:
  explicit SpatialTargetTracker(double match_radius_m = 0.055, size_t window_size = 12)
  : match_radius_sq_((std::isfinite(match_radius_m) && match_radius_m > 0.0) ?
      (match_radius_m * match_radius_m) : (0.055 * 0.055)),
    estimator_(window_size, 0.001,
      (std::isfinite(match_radius_m) && match_radius_m > 0.0) ? match_radius_m : 0.055) {}

  void clear()
  {
    tracks_.clear();
    estimator_.clear();
    next_id_ = 1;
  }

  void remove_near(const Vec3 & xyz, double radius_m)
  {
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) ||
      !std::isfinite(radius_m) || radius_m < 0.0)
    {
      return;
    }
    const double r_sq = radius_m * radius_m;
    for (auto it = tracks_.begin(); it != tracks_.end(); ) {
      const double dx = it->xyz[0] - xyz[0];
      const double dy = it->xyz[1] - xyz[1];
      if ((dx * dx + dy * dy) <= r_sq) {
        estimator_.clear(it->track_key);
        it = tracks_.erase(it);
      } else {
        ++it;
      }
    }
  }

  std::pair<std::string, Vec3> update_observation(
    const std::string & base_label, const Vec3 & xyz, double weight = 1.0)
  {
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
      return {"", Vec3{}};
    }
    Track * best = nullptr;
    double best_d2 = match_radius_sq_;
    for (auto & tr : tracks_) {
      const double dx = tr.xyz[0] - xyz[0];
      const double dy = tr.xyz[1] - xyz[1];
      const double d2 = dx * dx + dy * dy;
      if (d2 <= best_d2) {
        best_d2 = d2;
        best = &tr;
      }
    }
    if (best == nullptr) {
      const std::string prefix = base_label.empty() ? "object" : to_lower_trim(base_label);
      const std::string key = prefix + "#" + std::to_string(next_id_++);
      const Vec3 fused = estimator_.add_observation(key, xyz, weight);
      tracks_.push_back(Track{key, fused});
      return {key, fused};
    }
    best->xyz = estimator_.add_observation(best->track_key, xyz, weight);
    return {best->track_key, best->xyz};
  }

  std::optional<Vec3> estimate_track(const std::string & track_key) const
  {
    return estimator_.estimate(track_key);
  }

private:
  struct Track
  {
    std::string track_key;
    Vec3 xyz{};
  };

  double match_radius_sq_;
  TargetPoseEstimator estimator_;
  std::vector<Track> tracks_;
  int next_id_ = 1;
};

inline bool is_position_excluded(
  const Vec3 & xyz, const std::vector<Vec3> & picked_positions, double exclusion_radius_m) noexcept
{
  const double r_sq = exclusion_radius_m * exclusion_radius_m;
  for (const auto & p : picked_positions) {
    const double dx = xyz[0] - p[0];
    const double dy = xyz[1] - p[1];
    if ((dx * dx + dy * dy) <= r_sq) {
      return true;
    }
  }
  return false;
}

struct ProjectedDetection
{
  Vec3 xyz{};
  double weight = 1.0;
  bool is_clean = true;
};

inline std::optional<ProjectedDetection> project_detection_with_weight(
  const DetectionItem & item,
  const CameraConfig & cam_cfg,
  double plane_z,
  const Joint4 & joints,
  const ArmGeometry & geom = ArmGeometry(),
  double min_r = 0.18,
  double max_r = 0.36) noexcept
{
  const auto intr = cam_cfg.to_intrinsics();
  Vec3 cam_pos{};
  Mat3 r_base_opt{};
  if (cam_cfg.eye_in_hand) {
    const auto pose = eye_in_hand_camera_pose(joints, geom, cam_cfg.to_mount());
    cam_pos = pose.first;
    r_base_opt = pose.second;
  } else {
    cam_pos = cam_cfg.static_xyz;
    constexpr Mat3 r_cam_opt = {{{0.0, 0.0, 1.0}, {-1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}}};
    r_base_opt = mat3_mul(rot_y(cam_cfg.static_pitch_rad), r_cam_opt);
  }
  auto pt = pixel_to_base_3d(item.cx, item.cy, plane_z, cam_pos, r_base_opt, intr, min_r, max_r);
  if (!pt.has_value()) {
    return std::nullopt;
  }
  const double weight = detection_quality_weight(
      item.cx, item.cy, item.width, item.height, item.score, cam_cfg.width, cam_cfg.height);
  const bool clean =
    is_detection_clean(item.cx, item.cy, item.width, item.height, cam_cfg.width, cam_cfg.height);
  return ProjectedDetection{*pt, weight, clean};
}

inline bool is_class_allowed(
  const DetectionItem & item, const std::vector<std::string> & allowed_classes)
{
  if (allowed_classes.empty()) {
    return true;
  }
  const std::string l_key = to_lower_trim(item.label);
  const std::string c_key = to_lower_trim(item.class_id);
  for (const auto & c : allowed_classes) {
    const std::string ac = to_lower_trim(c);
    if (ac == "*" || ac == l_key || ac == c_key) {
      return true;
    }
  }
  return false;
}

inline std::optional<DetectionItem> select_grasp_candidate(
  const std::vector<DetectionItem> & items,
  const std::vector<std::string> & allowed_classes,
  double min_confidence,
  double max_width_ratio,
  int image_width,
  const std::set<std::string> & exclude_labels = {},
  const std::string & preferred_label = "",
  bool require_preferred = false)
{
  std::set<std::string> excluded;
  for (const auto & e : exclude_labels) {
    excluded.insert(to_lower_trim(e));
  }
  const std::string pref = to_lower_trim(preferred_label);

  std::optional<DetectionItem> best;
  double best_rank = -1.0;
  for (const auto & item : items) {
    const std::string l_key = to_lower_trim(item.label);
    if (excluded.count(l_key)) {
      continue;
    }
    if (require_preferred && !pref.empty() && l_key != pref) {
      continue;
    }
    if (!is_class_allowed(item, allowed_classes)) {
      continue;
    }
    if (item.score < min_confidence) {
      continue;
    }
    if (image_width > 0 && (item.width / static_cast<double>(image_width)) > max_width_ratio) {
      continue;
    }
    double rank = item.score + (l_key == pref && !pref.empty() ? 2.0 : 0.0);
    if (rank > best_rank) {
      best_rank = rank;
      best = item;
    }
  }
  return best;
}

// During overhead visual alignment, select the visual landmark closest to the camera
// optical center (or nearest in 3D XY to ref_target_xyz) without relying on unique colors.
inline std::optional<DetectionItem> select_nearest_visual_landmark(
  const std::vector<DetectionItem> & items,
  const std::vector<std::string> & allowed_classes,
  double min_confidence,
  double max_width_ratio,
  const CameraConfig & cam_cfg,
  const Joint4 & joints,
  const Vec3 & ref_target_xyz,
  const ArmGeometry & geom = ArmGeometry(),
  double max_xy_dist_m = 0.075)
{
  const auto intr = cam_cfg.to_intrinsics();
  std::optional<DetectionItem> best;
  double best_cost = std::numeric_limits<double>::infinity();

  for (const auto & item : items) {
    if (!is_class_allowed(item, allowed_classes)) {
      continue;
    }
    if (item.score < min_confidence) {
      continue;
    }
    if (cam_cfg.width > 0 &&
      (item.width / static_cast<double>(cam_cfg.width)) > max_width_ratio)
    {
      continue;
    }
    auto proj = project_detection_with_weight(
        item, cam_cfg, ref_target_xyz[2], joints, geom, 0.05, 0.65);
    if (!proj.has_value()) {
      continue;
    }
    const double d_xy = std::hypot(
        proj->xyz[0] - ref_target_xyz[0], proj->xyz[1] - ref_target_xyz[1]);
    if (d_xy > max_xy_dist_m) {
      continue;
    }
    const double px_dist = std::hypot(item.cx - intr.cx(), item.cy - intr.cy());
    const double cost = d_xy + 1e-4 * px_dist;
    if (cost < best_cost) {
      best_cost = cost;
      best = item;
    }
  }
  return best;
}

inline std::optional<GraspPlan> build_grasp_plan(
  const Vec3 & target_xyz,
  const GraspConfig & cfg,
  const ArmGeometry & geom = ArmGeometry(),
  const std::optional<Joint4> & ref_joints = std::nullopt,
  const EyeInHandMount & mount = EyeInHandMount()) noexcept
{
  if (!std::isfinite(target_xyz[0]) || !std::isfinite(target_xyz[1]) ||
    !std::isfinite(target_xyz[2]))
  {
    return std::nullopt;
  }
  const double r = std::sqrt(target_xyz[0] * target_xyz[0] + target_xyz[1] * target_xyz[1]);
  if (r < cfg.workspace_min_r || r > cfg.workspace_max_r) {
    return std::nullopt;
  }
  const Vec3 pre_xyz{target_xyz[0], target_xyz[1], target_xyz[2] + cfg.approach_height_m};
  const Vec3 lift_xyz{target_xyz[0], target_xyz[1], target_xyz[2] + cfg.lift_height_m};
  auto pre_q = solve_ik_4dof(
      pre_xyz, geom, true, ref_joints, cfg.tip_pitch_rad, cfg.strict_vertical_pitch,
      cfg.pitch_search_deg);
  if (!pre_q.has_value()) {
    return std::nullopt;
  }

  auto grasp_q = solve_ik_4dof(
      target_xyz, geom, true, *pre_q, cfg.tip_pitch_rad, cfg.strict_vertical_pitch,
      cfg.pitch_search_deg);
  if (!grasp_q.has_value()) {
    return std::nullopt;
  }

  auto lift_q = solve_ik_4dof(
      lift_xyz, geom, true, *grasp_q, cfg.tip_pitch_rad, cfg.strict_vertical_pitch,
      cfg.pitch_search_deg);
  if (!lift_q.has_value()) {
    return std::nullopt;
  }

  GraspPlan plan;
  plan.target_xyz = target_xyz;
  plan.pre_grasp_xyz = pre_xyz;
  plan.lift_xyz = lift_xyz;
  plan.pre_grasp_joints = *pre_q;
  plan.grasp_joints = *grasp_q;
  plan.lift_joints = *lift_q;
  plan.drop_joints = cfg.drop_joints;
  plan.stow_joints = cfg.stow_joints;

  const Vec3 insp_xyz = compute_camera_centered_hover_xyz(
      target_xyz, cfg.inspect_height_m, geom, mount,
      cfg.tip_pitch_rad, cfg.strict_vertical_pitch, cfg.pitch_search_deg);
  auto insp_q = solve_ik_4dof(
      insp_xyz, geom, true, ref_joints,
      cfg.tip_pitch_rad, cfg.strict_vertical_pitch, cfg.pitch_search_deg);
  if (insp_q.has_value()) {
    plan.inspect_xyz = insp_xyz;
    plan.inspect_joints = *insp_q;
  }
  return plan;
}

inline Joint4 interpolate_trajectory(
  const std::vector<double> & times_s,
  const std::vector<Joint4> & positions,
  double query_t) noexcept
{
  if (times_s.empty() || positions.empty() || times_s.size() != positions.size()) {
    return Joint4{};
  }
  if (!std::isfinite(query_t) || query_t <= times_s.front() || times_s.size() == 1) {
    return positions.front();
  }
  if (query_t >= times_s.back()) {
    return positions.back();
  }

  auto it = std::upper_bound(times_s.begin(), times_s.end(), query_t);
  size_t hi = static_cast<size_t>(std::distance(times_s.begin(), it));
  if (hi == 0) {
    return positions.front();
  }
  if (hi >= times_s.size()) {
    return positions.back();
  }
  const size_t lo = hi - 1;
  const double span = times_s[hi] - times_s[lo];
  const double alpha = (span <= 1e-9) ? 0.0 : (query_t - times_s[lo]) / span;
  const Joint4 & p0 = positions[lo];
  const Joint4 & p1 = positions[hi];
  return Joint4{
    p0[0] + alpha * (p1[0] - p0[0]),
    p0[1] + alpha * (p1[1] - p0[1]),
    p0[2] + alpha * (p1[2] - p0[2]),
    p0[3] + alpha * (p1[3] - p0[3]),
  };
}

// C1-continuous cubic Hermite interpolation using both waypoint positions and velocities.
inline Joint4 interpolate_trajectory_hermite(
  const std::vector<double> & times_s,
  const std::vector<Joint4> & positions,
  const std::vector<Joint4> & velocities,
  double query_t) noexcept
{
  if (velocities.size() != positions.size()) {
    return interpolate_trajectory(times_s, positions, query_t);
  }
  if (times_s.empty() || positions.empty() || times_s.size() != positions.size()) {
    return Joint4{};
  }
  if (!std::isfinite(query_t) || query_t <= times_s.front() || times_s.size() == 1) {
    return positions.front();
  }
  if (query_t >= times_s.back()) {
    return positions.back();
  }

  auto it = std::upper_bound(times_s.begin(), times_s.end(), query_t);
  size_t hi = static_cast<size_t>(std::distance(times_s.begin(), it));
  if (hi == 0) {
    return positions.front();
  }
  if (hi >= times_s.size()) {
    return positions.back();
  }
  const size_t lo = hi - 1;
  const double dt = times_s[hi] - times_s[lo];
  if (dt <= 1e-9) {
    return positions[hi];
  }
  const double u = (query_t - times_s[lo]) / dt;
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
  const double h10 = (u3 - 2.0 * u2 + u) * dt;
  const double h01 = -2.0 * u3 + 3.0 * u2;
  const double h11 = (u3 - u2) * dt;

  const Joint4 & p0 = positions[lo];
  const Joint4 & p1 = positions[hi];
  const Joint4 & v0 = velocities[lo];
  const Joint4 & v1 = velocities[hi];
  return Joint4{
    h00 * p0[0] + h10 * v0[0] + h01 * p1[0] + h11 * v1[0],
    h00 * p0[1] + h10 * v0[1] + h01 * p1[1] + h11 * v1[1],
    h00 * p0[2] + h10 * v0[2] + h01 * p1[2] + h11 * v1[2],
    h00 * p0[3] + h10 * v0[3] + h01 * p1[3] + h11 * v1[3],
  };
}

inline std::optional<std::string> resolve_gz_pose_model(
  const std::string & frame_id, const std::vector<std::string> & known_models)
{
  const std::string name = to_lower_trim(frame_id);
  if (name.empty()) {
    return std::nullopt;
  }
  for (const auto & model : known_models) {
    const std::string ml = to_lower_trim(model);
    if (name == ml ||
      name.rfind(ml + "::", 0) == 0 ||
      name.rfind(ml + "/", 0) == 0 ||
      (name.size() > ml.size() && name.compare(name.size() - ml.size() - 1, ml.size() + 1,
        "/" + ml) == 0))
    {
      return model;
    }
  }
  return std::nullopt;
}

inline std::optional<std::string> map_label_to_model(
  const std::string & label, const std::vector<std::string> & known_models)
{
  const std::string key = normalize_landmark_label_key(label);
  if (key.empty()) {
    return std::nullopt;
  }
  for (const auto & m : known_models) {
    if (key == to_lower_trim(m)) {
      return m;
    }
  }
  return std::nullopt;
}

struct GraspCaptureResult
{
  bool attached = false;
  std::string model;
  std::string reason;
  std::string nearest_model;
  double error_mm = -1.0;
  double d_xy_mm = -1.0;
  double d_z_mm = -1.0;
  Vec3 tcp_xyz{};
  Vec3 obj_xyz{};
  bool has_obj_xyz = false;
};

inline GraspCaptureResult evaluate_grasp_capture(
  const Vec3 & tcp_xyz,
  const std::unordered_map<std::string, Vec3> & model_poses,
  const std::vector<std::string> & known_models,
  double xy_tol_m = 0.042,
  double z_tol_m = 0.055,
  const std::string & preferred_model = "")
{
  GraspCaptureResult res;
  res.tcp_xyz = tcp_xyz;
  if (!std::isfinite(tcp_xyz[0]) || !std::isfinite(tcp_xyz[1]) || !std::isfinite(tcp_xyz[2]) ||
    !std::isfinite(xy_tol_m) || !std::isfinite(z_tol_m) || xy_tol_m < 0.0 || z_tol_m < 0.0)
  {
    res.reason = "invalid_tcp_or_tolerance";
    return res;
  }

  std::string best_model;
  double best_rank = std::numeric_limits<double>::infinity();
  std::string nearest_model;
  double nearest_dist = std::numeric_limits<double>::infinity();
  double nearest_dxy = std::numeric_limits<double>::infinity();
  double nearest_dz = std::numeric_limits<double>::infinity();
  Vec3 nearest_xyz{};

  for (const auto & model : known_models) {
    auto it = model_poses.find(model);
    if (it == model_poses.end()) {
      continue;
    }
    const Vec3 & obj = it->second;
    if (!std::isfinite(obj[0]) || !std::isfinite(obj[1]) || !std::isfinite(obj[2])) {
      continue;
    }
    const double d_xy = std::hypot(tcp_xyz[0] - obj[0], tcp_xyz[1] - obj[1]);
    const double d_z = std::abs(tcp_xyz[2] - obj[2]);
    const double dist = std::hypot(d_xy, d_z);

    if (dist < nearest_dist) {
      nearest_dist = dist;
      nearest_model = model;
      nearest_dxy = d_xy;
      nearest_dz = d_z;
      nearest_xyz = obj;
    }
    if (d_xy <= xy_tol_m && d_z <= z_tol_m) {
      const double rank = dist - (model == preferred_model ? 0.008 : 0.0);
      if (rank < best_rank) {
        best_rank = rank;
        best_model = model;
      }
    }
  }

  if (!best_model.empty()) {
    const Vec3 & obj = model_poses.at(best_model);
    const double d_xy = std::hypot(tcp_xyz[0] - obj[0], tcp_xyz[1] - obj[1]);
    const double d_z = std::abs(tcp_xyz[2] - obj[2]);
    res.attached = true;
    res.model = best_model;
    res.nearest_model = best_model;
    res.error_mm = std::round(std::hypot(d_xy, d_z) * 100000.0) / 100.0;
    res.d_xy_mm = std::round(d_xy * 100000.0) / 100.0;
    res.d_z_mm = std::round(d_z * 100000.0) / 100.0;
    res.obj_xyz = obj;
    res.has_obj_xyz = true;
    return res;
  }

  res.attached = false;
  res.reason = nearest_model.empty() ? "no_pose_data" : "out_of_jaw_envelope";
  res.nearest_model = nearest_model;
  if (!nearest_model.empty()) {
    res.error_mm = std::round(nearest_dist * 100000.0) / 100.0;
    res.d_xy_mm = std::round(nearest_dxy * 100000.0) / 100.0;
    res.d_z_mm = std::round(nearest_dz * 100000.0) / 100.0;
    res.obj_xyz = nearest_xyz;
    res.has_obj_xyz = true;
  }
  return res;
}

struct ServoAxisMap
{
  double center_deg = 90.0;
  double sign = 1.0;
  int min_tenths = 0;
  int max_tenths = 1800;
};

inline int16_t rad_to_servo_tenths(double rad, const ServoAxisMap & axis = ServoAxisMap()) noexcept
{
  const int lo = std::min(axis.min_tenths, axis.max_tenths);
  const int hi = std::max(axis.min_tenths, axis.max_tenths);
  const double safe_rad = std::isfinite(rad) ? rad : 0.0;
  const double deg = axis.center_deg + axis.sign * (safe_rad * (180.0 / kPi));
  if (!std::isfinite(deg)) {
    return static_cast<int16_t>(std::clamp(static_cast<int>(std::llround(axis.center_deg * 10.0)),
        lo, hi));
  }
  const int tenths = static_cast<int>(std::llround(deg * 10.0));
  return static_cast<int16_t>(std::clamp(tenths, lo, hi));
}

inline double servo_tenths_to_rad(
  int16_t tenths,
  const ServoAxisMap & axis = ServoAxisMap()) noexcept
{
  const double sign = (std::isfinite(axis.sign) && std::abs(axis.sign) > 1e-9) ? axis.sign : 1.0;
  const double center = std::isfinite(axis.center_deg) ? axis.center_deg : 90.0;
  const double deg = static_cast<double>(tenths) * 0.1;
  return ((deg - center) / sign) * (kPi / 180.0);
}

inline uint8_t gripper_pos_to_cmd(double position_m, double close_threshold_m = 0.015) noexcept
{
  return (position_m <= close_threshold_m) ? 0U : 1U;
}

struct BasePose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// Re-expresses a target detected in virtual_arm_base_link at pose_at_det into
// virtual_arm_base_link after the mobile base has braked to pose_at_stop.
inline Vec3 compensate_target_for_base_motion(
  const Vec3 & target_arm_xyz,
  const BasePose2D & pose_at_det,
  const BasePose2D & pose_at_stop,
  double arm_mount_x = 0.0419,
  double arm_mount_y = 0.0) noexcept
{
  const double bx_det = target_arm_xyz[0] + arm_mount_x;
  const double by_det = target_arm_xyz[1] + arm_mount_y;
  const double c_det = std::cos(pose_at_det.yaw);
  const double s_det = std::sin(pose_at_det.yaw);
  const double wx = pose_at_det.x + c_det * bx_det - s_det * by_det;
  const double wy = pose_at_det.y + s_det * bx_det + c_det * by_det;

  const double dwx = wx - pose_at_stop.x;
  const double dwy = wy - pose_at_stop.y;
  const double c_stop = std::cos(pose_at_stop.yaw);
  const double s_stop = std::sin(pose_at_stop.yaw);
  const double bx_stop = c_stop * dwx + s_stop * dwy;
  const double by_stop = -s_stop * dwx + c_stop * dwy;

  return Vec3{bx_stop - arm_mount_x, by_stop - arm_mount_y, target_arm_xyz[2]};
}

// Returns the reverse distance [m] needed to bring an overshot target back into
// the center of the arm's reachable workspace (0 if already comfortably inside).
inline double compute_backup_distance_m(
  const Vec3 & comp_target_arm_xyz,
  double workspace_min_r,
  double workspace_max_r,
  double max_backup_m = 0.25) noexcept
{
  if (!std::isfinite(comp_target_arm_xyz[0]) || !std::isfinite(comp_target_arm_xyz[1]) ||
    !std::isfinite(workspace_min_r) || !std::isfinite(workspace_max_r) ||
    !std::isfinite(max_backup_m))
  {
    return 0.0;
  }
  const double r = std::hypot(comp_target_arm_xyz[0], comp_target_arm_xyz[1]);
  const double safe_min_r = workspace_min_r + 0.015;
  if (r >= safe_min_r && comp_target_arm_xyz[0] >= workspace_min_r * 0.85) {
    return 0.0;
  }
  const double ideal_x = 0.5 * (workspace_min_r + workspace_max_r);
  const double needed = ideal_x - comp_target_arm_xyz[0];
  return std::clamp(needed, 0.0, std::max(0.0, max_backup_m));
}

// Returns signed base shift [m] (+forward, -reverse) to bring a detected target into the
// reachable workspace center when the rover stops early (r > max_r) or overshoots (r < min_r).
inline double compute_base_reposition_m(
  const Vec3 & comp_target_arm_xyz,
  double workspace_min_r,
  double workspace_max_r,
  double max_shift_m = 0.45) noexcept
{
  if (!std::isfinite(comp_target_arm_xyz[0]) || !std::isfinite(comp_target_arm_xyz[1]) ||
    !std::isfinite(workspace_min_r) || !std::isfinite(workspace_max_r) ||
    !std::isfinite(max_shift_m))
  {
    return 0.0;
  }
  const double r = std::hypot(comp_target_arm_xyz[0], comp_target_arm_xyz[1]);
  const double safe_min_r = workspace_min_r + 0.015;
  const double safe_max_r = workspace_max_r - 0.015;
  if (r >= safe_min_r && r <= safe_max_r && comp_target_arm_xyz[0] >= workspace_min_r * 0.85) {
    return 0.0;
  }
  const double ideal_x = 0.5 * (workspace_min_r + workspace_max_r);
  // Positive shift = drive forward to close gap; negative = reverse to undo overshoot.
  const double shift = comp_target_arm_xyz[0] - ideal_x;
  return std::clamp(shift, -std::max(0.0, max_shift_m), std::max(0.0, max_shift_m));
}

struct BaseAlignmentManeuver
{
  double turn_rad = 0.0;   // In-place rotation [rad] (+CCW) to point chassis at target
  double drive_m = 0.0;    // Forward (+m) / reverse (-m) shift after turning
  bool needed = false;
};

// Computes a turn-then-drive chassis maneuver that places a detected target (in
// virtual_arm_base_link) directly in front of the arm at (x_ideal, y = 0).
inline BaseAlignmentManeuver compute_base_alignment_maneuver(
  const Vec3 & target_arm_xyz,
  double workspace_min_r,
  double workspace_max_r,
  double arm_mount_x = 0.0419,
  double arm_mount_y = 0.0,
  double xy_tol_m = 0.045,
  double max_turn_rad = 1.20,
  double max_drive_m = 0.50) noexcept
{
  BaseAlignmentManeuver m{};
  if (!std::isfinite(target_arm_xyz[0]) || !std::isfinite(target_arm_xyz[1]) ||
    !std::isfinite(workspace_min_r) || !std::isfinite(workspace_max_r) ||
    !std::isfinite(arm_mount_x) || !std::isfinite(arm_mount_y) ||
    !std::isfinite(xy_tol_m) || !std::isfinite(max_turn_rad) || !std::isfinite(max_drive_m))
  {
    return m;
  }
  const double safe_max_turn = std::max(0.0, max_turn_rad);
  const double safe_max_drive = std::max(0.0, max_drive_m);
  const double ideal_x = 0.5 * (workspace_min_r + workspace_max_r);
  const double r_arm = std::hypot(target_arm_xyz[0], target_arm_xyz[1]);
  const bool in_sweet_spot =
    (r_arm >= workspace_min_r + 0.025) &&
    (r_arm <= workspace_max_r - 0.025) &&
    (std::abs(target_arm_xyz[1]) <= xy_tol_m) &&
    (std::abs(target_arm_xyz[0] - ideal_x) <= xy_tol_m + 0.02);
  if (in_sweet_spot) {
    return m;
  }

  // Express target relative to chassis rotation center (base_footprint).
  const double px = target_arm_xyz[0] + arm_mount_x;
  const double py = target_arm_xyz[1] + arm_mount_y;
  const double dist_from_center = std::hypot(px, py);
  if (dist_from_center < 1e-4) {
    return m;
  }

  const double heading_to_target = std::atan2(py, px);
  const double ideal_center_dist = ideal_x + arm_mount_x;

  // Only turn if lateral offset is meaningful so tiny noise doesn't cause unnecessary spin.
  bool turn_clamped = false;
  if (std::abs(target_arm_xyz[1]) > 0.030 || std::abs(heading_to_target) > 0.08) {
    m.turn_rad = std::clamp(heading_to_target, -safe_max_turn, safe_max_turn);
    turn_clamped = (std::abs(heading_to_target) > safe_max_turn + 1e-6);
  }
  // If heading exceeded max_turn_rad, turn first before driving so we do not advance off-axis.
  if (!turn_clamped) {
    const double raw_drive = dist_from_center - ideal_center_dist;
    if (std::abs(raw_drive) > 0.020) {
      m.drive_m = std::clamp(raw_drive, -safe_max_drive, safe_max_drive);
    }
  }
  m.needed = (std::abs(m.turn_rad) > 0.03 || std::abs(m.drive_m) > 0.020);
  return m;
}

// Computes an oriented 4WS base alignment maneuver for elongated objects when the 4-DOF arm
// has no wrist-roll axis: steers chassis heading so parallel jaws (opening perpendicular to
// the arm radial ray) align with the object's short-axis yaw `grasp_yaw_rad`.
inline BaseAlignmentManeuver compute_oriented_base_alignment(
  const Vec3 & target_arm_xyz,
  double grasp_yaw_rad,
  double workspace_min_r,
  double workspace_max_r,
  double arm_mount_x = 0.0419,
  double arm_mount_y = 0.0,
  double xy_tol_m = 0.045,
  double max_turn_rad = 1.20,
  double max_drive_m = 0.50) noexcept
{
  auto m = compute_base_alignment_maneuver(
      target_arm_xyz, workspace_min_r, workspace_max_r,
      arm_mount_x, arm_mount_y, xy_tol_m, max_turn_rad, max_drive_m);
  if (!std::isfinite(grasp_yaw_rad) || std::abs(grasp_yaw_rad) < 1e-4 ||
    !std::isfinite(target_arm_xyz[0]) || !std::isfinite(target_arm_xyz[1]) ||
    !std::isfinite(max_turn_rad))
  {
    return m;
  }
  const double safe_max_turn = std::max(0.0, max_turn_rad);
  // Parallel jaws open along the tangential direction (radial + pi/2).
  // Desired radial approach yaw is perpendicular to grasp_yaw_rad; pick the +/-pi/2 branch
  // closest to the current target heading so the rover makes a minimal re-heading turn.
  const double px = target_arm_xyz[0] + arm_mount_x;
  const double py = target_arm_xyz[1] + arm_mount_y;
  const double cur_heading = std::atan2(py, px);
  const double cand_a = wrap_angle_pi(grasp_yaw_rad + 0.5 * kPi);
  const double cand_b = wrap_angle_pi(grasp_yaw_rad - 0.5 * kPi);
  const double err_a = wrap_angle_pi(cand_a - cur_heading);
  const double err_b = wrap_angle_pi(cand_b - cur_heading);
  const double yaw_err = (std::abs(err_a) <= std::abs(err_b)) ? err_a : err_b;
  if (std::abs(yaw_err) > 0.18 && std::abs(yaw_err) <= 0.75 && !m.needed) {
    // Limit in-place orientation twist so the target stays inside the arm's reachable radial band
    // and front hemisphere after the rover rotates.
    const double eff_max_turn = std::min(safe_max_turn, 0.35);
    double cand_turn = std::clamp(0.5 * yaw_err, -eff_max_turn, eff_max_turn);
    const double r_min_safe = workspace_min_r + 0.02;
    const double r_max_safe = workspace_max_r - 0.02;
    bool turn_safe = false;
    for (int attempt = 0; attempt < 3; ++attempt) {
      const double c = std::cos(cand_turn);
      const double s = std::sin(cand_turn);
      const double ax_new = (px * c + py * s) - arm_mount_x;
      const double ay_new = (-px * s + py * c) - arm_mount_y;
      const double r_new = std::hypot(ax_new, ay_new);
      if (ax_new > 0.05 && r_new >= r_min_safe && r_new <= r_max_safe) {
        turn_safe = true;
        break;
      }
      cand_turn *= 0.5;
    }
    if (turn_safe && std::abs(cand_turn) > 0.06) {
      m.turn_rad = cand_turn;
      m.needed = true;
    }
  }
  return m;
}

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__GRASP_CORE_HPP_
