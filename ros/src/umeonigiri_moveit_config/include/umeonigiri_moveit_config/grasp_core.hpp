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

inline double resolve_target_grasp_z(const std::string & label, double default_z = 0.045)
{
  const std::string key = to_lower_trim(label);
  if (key == "grasp_red_can") {
    return 0.045;
  }
  if (key == "grasp_green_bottle") {
    return 0.050;
  }
  if (key == "grasp_orange_box") {
    return 0.032;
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
};

struct CameraConfig
{
  int width = 640;
  int height = 480;
  double hfov_rad = 1.047;
  bool eye_in_hand = true;
  Vec3 wrist_xyz = {-0.045, 0.0, 0.030};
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
  double grasp_plane_z = 0.045;
  double approach_height_m = 0.12;
  double inspect_height_m = 0.16;
  double lift_height_m = 0.17;
  double tip_pitch_rad = kPi;
  double pitch_search_deg = 25.0;
  double workspace_min_r = 0.15;
  double workspace_max_r = 0.36;
  double gripper_open_m = 0.04;
  double gripper_close_m = 0.0;
  bool visual_align_enabled = true;
  double align_tolerance_m = 0.0005;
  int max_align_iters = 3;
  double align_settle_sec = 0.12;
  int mission_target_count = 3;
  Joint4 look_floor_joints = {0.0, -0.35, 1.55, 1.65};
  Joint4 drop_joints = {1.571, 0.466, 1.437, 1.239};
  Joint4 stow_joints = {0.0, -0.80, 1.50, 0.90};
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
  : required_frames_(std::max(1, required_frames)), max_pixel_jump_(max_pixel_jump) {}

  void reset() noexcept
  {
    count_ = 0;
    last_label_.clear();
  }

  std::pair<bool, int> update(const std::optional<DetectionItem> & item)
  {
    if (!item.has_value()) {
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
  : max_samples_(max_samples) {}

  void push(double stamp_sec, const Joint4 & joints)
  {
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
    if (n == 0) {return fallback;}
    if (n == 1 || stamp_sec <= 0.0) {return joints_.back();}
    if (stamp_sec >= stamps_.back()) {
      return ((stamp_sec - stamps_.back()) <= max_extrap_sec) ? joints_.back() : fallback;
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

  bool is_stationary(double window_sec = 0.08, double max_delta_rad = 0.015) const
  {
    if (stamps_.size() < 2) {return true;}
    const double latest_t = stamps_.back();
    const Joint4 & latest_q = joints_.back();
    for (size_t i = stamps_.size() - 1; i > 0; --i) {
      const size_t idx = i - 1;
      if (latest_t - stamps_[idx] >= window_sec) {
        const Joint4 & q_prev = joints_[idx];
        double md = 0.0;
        for (int j = 0; j < 4; ++j) {
          md = std::max(md, std::abs(latest_q[j] - q_prev[j]));
        }
        return md <= max_delta_rad;
      }
    }
    return true;
  }

private:
  size_t max_samples_;
  std::deque<double> stamps_;
  std::deque<Joint4> joints_;
};

class TargetPoseEstimator {
public:
  TargetPoseEstimator(
    size_t window_size = 12, double huber_delta_m = 0.002, double outlier_gate_m = 0.045)
  : window_size_(std::max<size_t>(1, window_size)),
    huber_delta_m_(huber_delta_m),
    outlier_gate_sq_(outlier_gate_m * outlier_gate_m) {}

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
    buf.push_back(Sample{xyz[0], xyz[1], xyz[2], std::max(1e-3, weight)});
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
    double wx = 0.0, wy = 0.0, wz = 0.0, wsum = 0.0;
    for (const auto & s : buf) {
      wx += s.x * s.w;
      wy += s.y * s.w;
      wz += s.z * s.w;
      wsum += s.w;
    }
    double ex = wx / wsum;
    double ey = wy / wsum;
    double ez = wz / wsum;

    // Huber-IRLS with early convergence exit for sub-millimeter outlier-resistant fusion.
    const double delta_sq = huber_delta_m_ * huber_delta_m_;
    for (int iter = 0; iter < 4; ++iter) {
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
  double min_r = 0.15,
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
  std::set<std::string> allowed;
  for (const auto & c : allowed_classes) {
    allowed.insert(to_lower_trim(c));
  }
  std::set<std::string> excluded;
  for (const auto & e : exclude_labels) {
    excluded.insert(to_lower_trim(e));
  }
  const std::string pref = to_lower_trim(preferred_label);

  std::optional<DetectionItem> best;
  double best_rank = -1.0;
  for (const auto & item : items) {
    const std::string l_key = to_lower_trim(item.label);
    const std::string c_key = to_lower_trim(item.class_id);
    if (excluded.count(l_key)) {
      continue;
    }
    if (require_preferred && !pref.empty() && l_key != pref) {
      continue;
    }
    if (!allowed.empty() && !allowed.count(l_key) && !allowed.count(c_key)) {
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

inline std::optional<GraspPlan> build_grasp_plan(
  const Vec3 & target_xyz,
  const GraspConfig & cfg,
  const ArmGeometry & geom = ArmGeometry(),
  const std::optional<Joint4> & ref_joints = std::nullopt,
  const EyeInHandMount & mount = EyeInHandMount()) noexcept
{
  const double r = std::sqrt(target_xyz[0] * target_xyz[0] + target_xyz[1] * target_xyz[1]);
  if (r < cfg.workspace_min_r || r > cfg.workspace_max_r) {
    return std::nullopt;
  }
  const Vec3 pre_xyz{target_xyz[0], target_xyz[1], target_xyz[2] + cfg.approach_height_m};
  const Vec3 lift_xyz{target_xyz[0], target_xyz[1], target_xyz[2] + cfg.lift_height_m};

  auto pre_q = solve_ik_4dof(
      pre_xyz, geom, cfg.tip_pitch_rad, cfg.pitch_search_deg, 2.5, true, ref_joints);
  if (!pre_q.has_value()) {
    return std::nullopt;
  }

  auto grasp_q = solve_ik_4dof(
      target_xyz, geom, cfg.tip_pitch_rad, cfg.pitch_search_deg, 2.5, true, *pre_q);
  if (!grasp_q.has_value()) {
    return std::nullopt;
  }

  auto lift_q = solve_ik_4dof(
      lift_xyz, geom, cfg.tip_pitch_rad, cfg.pitch_search_deg, 2.5, true, *grasp_q);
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
      target_xyz, cfg.inspect_height_m, geom, mount);
  auto insp_q = solve_ik_4dof(
      insp_xyz, geom, cfg.tip_pitch_rad, cfg.pitch_search_deg, 2.5, true, ref_joints);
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
  if (times_s.empty() || positions.empty()) {
    return Joint4{};
  }
  if (query_t <= times_s.front() || times_s.size() == 1) {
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
  if (times_s.empty() || positions.empty()) {
    return Joint4{};
  }
  if (query_t <= times_s.front() || times_s.size() == 1) {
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
  const std::string key = to_lower_trim(label);
  if (key.empty()) {
    return std::nullopt;
  }
  for (const auto & m : known_models) {
    if (key == to_lower_trim(m)) {
      return m;
    }
  }
  const std::array<std::pair<const char *, const char *>, 4> kw = {{
    {"red", "grasp_red_can"},
    {"green", "grasp_green_bottle"},
    {"orange", "grasp_orange_box"},
    {"box", "grasp_orange_box"},
  }};
  for (const auto & [tok, target] : kw) {
    if (key.find(tok) != std::string::npos) {
      for (const auto & m : known_models) {
        if (m == target) {
          return m;
        }
      }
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
  const double deg = axis.center_deg + axis.sign * (rad * (180.0 / kPi));
  const int tenths = static_cast<int>(std::llround(deg * 10.0));
  return static_cast<int16_t>(std::clamp(tenths, axis.min_tenths, axis.max_tenths));
}

inline uint8_t gripper_pos_to_cmd(double position_m, double close_threshold_m = 0.015) noexcept
{
  return (position_m <= close_threshold_m) ? 0U : 1U;
}

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__GRASP_CORE_HPP_
