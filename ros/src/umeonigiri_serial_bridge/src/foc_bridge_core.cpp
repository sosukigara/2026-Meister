#include "umeonigiri_serial_bridge/foc_bridge_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <charconv>
#include <string_view>
#include <stdexcept>
#include <utility>
#include <vector>

namespace umeonigiri_serial_bridge {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kReopenIntervalS = 2.0;
constexpr int kArmRoleTimeoutMs = 800;
constexpr int kArmCalTimeoutMs = 8000;
constexpr int kArmReadSliceMs = 20;

FocParsedLine ParseFocLineView(std::string_view line) {
  FocParsedLine out;
  while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
    line.remove_suffix(1);
  }
  if (line.empty()) {
    return out;
  }
  auto starts_with = [](std::string_view s, std::string_view prefix) {
    return s.size() >= prefix.size() && s.substr(0, prefix.size()) == prefix;
  };
  std::string_view token = line;
  if (starts_with(token, "#M0 ") || starts_with(token, "#M1 ")) {
    token.remove_prefix(4);
    if (token == "FAULT" || starts_with(token, "FAULT ") ||
        token == "GUARD" || starts_with(token, "GUARD ") ||
        token == "OC_TOTAL" || starts_with(token, "OC_TOTAL ") ||
        token == "CAL_FAIL" || starts_with(token, "CAL_FAIL ") ||
        token == "ALIGN_FAIL" || starts_with(token, "ALIGN_FAIL ")) {
      out.is_fault = true;
      out.fault_text.assign(line.data(), line.size());
      return out;
    }
  }
  if (line == "#FAULT" || line.rfind("#FAULT ", 0) == 0 ||
      line == "#GUARD" || line.rfind("#GUARD ", 0) == 0 ||
      line == "#OC_TOTAL" || line.rfind("#OC_TOTAL ", 0) == 0 ||
      line == "#CAL_FAIL" || line.rfind("#CAL_FAIL ", 0) == 0 ||
      line == "#ALIGN_FAIL" || line.rfind("#ALIGN_FAIL ", 0) == 0) {
    out.is_fault = true;
    out.fault_text.assign(line.data(), line.size());
    return out;
  }
  if (line.rfind("#ROLE ", 0) == 0) {
    std::string_view role = line.substr(6);
    while (!role.empty() && (role.back() == '\r' || role.back() == ' ')) {
      role.remove_suffix(1);
    }
    out.role_name.assign(role.data(), role.size());
    return out;
  }
  if (line[0] == '#') {
    return out;
  }

  // Telemetry CSV: t_s,ch,mech_rad,vel_rps,iq_a,mode[,id_a,vq_v,vd_v]
  std::string_view cols[6];
  std::size_t col_idx = 0;
  std::size_t start = 0;
  while (col_idx < 6 && start <= line.size()) {
    const std::size_t comma = line.find(',', start);
    if (comma == std::string_view::npos) {
      cols[col_idx++] = line.substr(start);
      break;
    }
    cols[col_idx++] = line.substr(start, comma - start);
    start = comma + 1;
  }
  if (col_idx < 6) {
    return out;
  }
  auto parse_double = [](std::string_view s, double& dst) -> bool {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), dst);
    return ec == std::errc{} && ptr == s.data() + s.size() && std::isfinite(dst);
  };
  auto parse_int = [](std::string_view s, int& dst) -> bool {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), dst);
    return ec == std::errc{} && ptr == s.data() + s.size();
  };
  if (parse_double(cols[0], out.telemetry.t_s) &&
      parse_int(cols[1], out.telemetry.ch) &&
      parse_double(cols[2], out.telemetry.mech_rad) &&
      parse_double(cols[3], out.telemetry.vel_rps) &&
      parse_double(cols[4], out.telemetry.iq_a)) {
    out.telemetry.mode.assign(cols[5].data(), cols[5].size());
    out.has_telemetry = true;
  }
  return out;
}

template <typename Fn>
class ScopeExitGuard {
 public:
  explicit ScopeExitGuard(Fn fn) : fn_(std::move(fn)) {}
  ScopeExitGuard(const ScopeExitGuard&) = delete;
  ScopeExitGuard& operator=(const ScopeExitGuard&) = delete;
  ~ScopeExitGuard() {
    try {
      fn_();
    } catch (...) {
    }
  }

 private:
  Fn fn_;
};

struct PendingBoardState {
  std::size_t board_idx = 0;
  uint8_t seq = 0;
  sl_proto::DualStateFeedback feedback;
};

struct PendingDebug {
  std::size_t board_idx = 0;
  uint8_t seq = 0;
  sl_proto::DebugStateFeedback feedback;
};

struct PendingFault {
  std::size_t board_idx = 0;
  uint8_t seq = 0;
  sl_proto::FaultEvent event;
};

struct PendingCommand {
  std::size_t board_idx = 0;
  uint8_t seq = 0;
  sl_proto::DualVelCommand command;
};

void FlushTelemetryCallbacks(
    const std::shared_ptr<const FocTelemetryCallbacks>& callbacks,
    const std::vector<PendingBoardState>& board_states,
    const std::vector<PendingDebug>& debugs, const std::vector<PendingFault>& faults) {
  if (!callbacks) {
    return;
  }
  if (callbacks->on_board_state) {
    for (const PendingBoardState& p : board_states) {
      try {
        callbacks->on_board_state(p.board_idx, p.seq, p.feedback);
      } catch (...) {
      }
    }
  }
  if (callbacks->on_debug) {
    for (const PendingDebug& p : debugs) {
      try {
        callbacks->on_debug(p.board_idx, p.seq, p.feedback);
      } catch (...) {
      }
    }
  }
  if (callbacks->on_fault) {
    for (const PendingFault& p : faults) {
      try {
        callbacks->on_fault(p.board_idx, p.seq, p.event);
      } catch (...) {
      }
    }
  }
}

void FlushCommandCallbacks(const std::shared_ptr<const FocTelemetryCallbacks>& callbacks,
                           const std::vector<PendingCommand>& commands) {
  if (!callbacks || !callbacks->on_command) {
    return;
  }
  for (const PendingCommand& p : commands) {
    try {
      callbacks->on_command(p.board_idx, p.seq, p.command);
    } catch (...) {
    }
  }
}

}  // namespace

double LinearMpsToMotorRps(double v_mps, double wheel_diameter_m, double gear_ratio,
                           double max_motor_rps) {
  if (!std::isfinite(wheel_diameter_m) || wheel_diameter_m <= 0.0 ||
      !std::isfinite(gear_ratio) || gear_ratio <= 0.0 ||
      !std::isfinite(max_motor_rps) || max_motor_rps <= 0.0) {
    throw std::invalid_argument("wheel_diameter_m, gear_ratio, max_motor_rps must be positive");
  }
  if (!std::isfinite(v_mps)) {
    return 0.0;
  }
  const double wheel_circumference = kPi * wheel_diameter_m;
  const double motor_rps = (v_mps / wheel_circumference) * gear_ratio;
  return std::clamp(motor_rps, -max_motor_rps, max_motor_rps);
}

double MotorRpsToWheelRadPerSec(double motor_rps, double gear_ratio) noexcept {
  if (!std::isfinite(motor_rps) || !std::isfinite(gear_ratio) || gear_ratio <= 0.0) {
    return 0.0;
  }
  return (motor_rps / gear_ratio) * (2.0 * kPi);
}

std::string FormatWheelVelocityCommands(double rps_m0, double rps_m1) {
  const double safe_m0 = std::isfinite(rps_m0) ? rps_m0 : 0.0;
  const double safe_m1 = std::isfinite(rps_m1) ? rps_m1 : 0.0;
  char buf[96];
  const int n = std::snprintf(buf, sizeof(buf), "M 0\nW %.3f\nM 1\nW %.3f\n", safe_m0, safe_m1);
  return (n > 0) ? std::string(buf, static_cast<std::size_t>(std::min<int>(n, sizeof(buf) - 1)))
                 : std::string();
}

FocParsedLine ParseFocLine(const std::string& line) {
  return ParseFocLineView(line);
}

FocBridgeCore::FocBridgeCore(FocBridgeParams params, LinkFactory factory, Clock clock)
    : params_(std::move(params)),
      factory_(std::move(factory)),
      clock_(std::move(clock)),
      last_cmd_time_s_(clock_()) {}

void FocBridgeCore::SetTelemetryCallbacks(FocTelemetryCallbacks callbacks) {
  std::shared_ptr<const FocTelemetryCallbacks> stored;
  if (callbacks.on_board_state || callbacks.on_debug || callbacks.on_fault ||
      callbacks.on_command) {
    stored = std::make_shared<const FocTelemetryCallbacks>(std::move(callbacks));
  }
  std::atomic_store(&telemetry_callbacks_, std::move(stored));
}

std::shared_ptr<SerialIo> FocBridgeCore::EnsureLink(std::size_t board_idx, std::string* error,
                                                    bool force_open) {
  if (board_idx >= kFocBoardCount) {
    return nullptr;
  }
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (links_[board_idx]) {
      return links_[board_idx];
    }
    if (opening_[board_idx]) {
      if (error) {
        *error = "serial open already in progress";
      }
      return nullptr;
    }
    const double now = clock_();
    if (!force_open && now < next_open_attempt_s_[board_idx]) {
      if (error) {
        *error = "reopen backoff active";
      }
      return nullptr;
    }
    next_open_attempt_s_[board_idx] = now + kReopenIntervalS;
    opening_[board_idx] = true;
  }
  struct OpeningResetGuard {
    std::mutex& mtx;
    bool& flag;
    ~OpeningResetGuard() {
      std::lock_guard<std::mutex> lk(mtx);
      flag = false;
    }
  } opening_guard{state_mtx_, opening_[board_idx]};
  if (params_.boards[board_idx].port.empty()) {
    if (error) {
      *error = "empty serial port";
    }
    return nullptr;
  }
  std::shared_ptr<SerialIo> opened;
  try {
    opened = factory_(params_.boards[board_idx].port, params_.baud);
  } catch (const std::exception& e) {
    if (error) {
      *error = e.what();
    }
    return nullptr;
  }
  if (!opened) {
    if (error) {
      *error = "factory returned no link";
    }
    return nullptr;
  }
  std::lock_guard<std::mutex> lock(state_mtx_);
  if (!links_[board_idx]) {
    links_[board_idx] = std::move(opened);
  }
  return links_[board_idx];
}

void FocBridgeCore::DropLink(std::size_t board_idx, const std::shared_ptr<SerialIo>& expected) {
  if (board_idx >= kFocBoardCount) {
    return;
  }
  std::shared_ptr<SerialIo> broken;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (expected && links_[board_idx] != expected) {
      return;
    }
    broken = std::move(links_[board_idx]);
    // Clear stale wheel telemetry so disconnected boards do not report frozen speeds or resync flags.
    for (std::size_t ch = 0; ch < 2; ++ch) {
      const std::size_t wheel_idx = board_idx * 2 + ch;
      measured_motor_rps_[wheel_idx] = 0.0;
      has_rx_sample_[wheel_idx] = false;
      wheel_resyncing_[wheel_idx] = false;
    }
  }
  {
    std::lock_guard<std::mutex> io_lock(io_mtx_[board_idx]);
    rx_buffers_[board_idx].clear();
    bin_decoders_[board_idx].reset();
  }
  broken.reset();
}

bool FocBridgeCore::WriteBoardBytes(std::size_t board_idx, const uint8_t* data, std::size_t len,
                                    std::string* error, bool force_open) {
  auto link = EnsureLink(board_idx, error, force_open);
  if (!link) {
    return false;
  }
  try {
    std::lock_guard<std::mutex> io_lock(io_mtx_[board_idx]);
    link->Write(data, len);
    return true;
  } catch (const std::exception& e) {
    if (error) {
      *error = e.what();
    }
    DropLink(board_idx, link);
    return false;
  }
}

bool FocBridgeCore::WriteBoard(std::size_t board_idx, std::string_view text,
                               std::string* error, bool force_open) {
  return WriteBoardBytes(board_idx, reinterpret_cast<const uint8_t*>(text.data()), text.size(),
                         error, force_open);
}

void FocBridgeCore::EmergencyStopAll() {
  std::array<std::shared_ptr<SerialIo>, kFocBoardCount> active_links{};
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    // Invalidate in-flight StepControl()/ArmAll() batches before the S frames are queued.
    ++stop_generation_;
    armed_ = false;
    target_motor_rps_.fill(0.0);
    measured_motor_rps_.fill(0.0);
    has_rx_sample_.fill(false);
    wheel_resyncing_.fill(false);
    last_sync_scale_ = 1.0;
    last_target_rps_.fill(0.0);
    last_sent_rps_.fill(0.0);
    has_last_sent_rps_ = false;
    sync_accel_hold_until_s_ = 0.0;
    active_links = links_;
  }
  // Waiting for an in-flight command batch guarantees the S frame is always written last,
  // so a concurrent StepControl() cannot re-arm motors after the stop.
  std::lock_guard<std::mutex> tx_lock(tx_mtx_);
  for (std::size_t i = 0; i < kFocBoardCount; ++i) {
    if (active_links[i]) {
      try {
        std::lock_guard<std::mutex> io_lock(io_mtx_[i]);
        if (params_.protocol == FocProtocol::kBinarySlProto) {
          uint8_t frame[sl_proto::kMaxFrameSize];
          const std::size_t n =
              sl_proto::EncodeEstop(frame, sizeof(frame), bin_tx_seq_[i]++, true, 1);
          if (n > 0) {
            active_links[i]->Write(frame, n);
          }
        } else {
          const char kStop[] = "S\n";
          active_links[i]->Write(reinterpret_cast<const uint8_t*>(kStop), sizeof(kStop) - 1);
        }
      } catch (const std::exception&) {
        DropLink(i, active_links[i]);
      }
    }
  }
}

void FocBridgeCore::OnCmdVel(double vx, double wz) {
  if (!std::isfinite(vx) || !std::isfinite(wz)) {
    return;
  }
  // Cap kinematic linear velocity to max_motor_rps so outer-wheel saturation scales all 6 wheels
  // proportionally instead of clipping individual wheels in LinearMpsToMotorRps().
  TwistKinematics eff_kin = params_.kinematics;
  if (params_.wheel_diameter_m > 0.0 && params_.gear_ratio > 0.0 && params_.max_motor_rps > 0.0) {
    const double max_vel_from_rps =
        (params_.max_motor_rps / params_.gear_ratio) * (kPi * params_.wheel_diameter_m);
    eff_kin.max_linear_vel_mps = std::min(eff_kin.max_linear_vel_mps, max_vel_from_rps);
  }
  const SixWheelCommand sw = TwistToSixWheelActuators(vx, wz, eff_kin);
  std::array<double, 6> rps{};
  for (std::size_t i = 0; i < 6; ++i) {
    const double wheel_mps =
        (static_cast<double>(sw.velocity_permille[i]) / 1000.0) *
        eff_kin.max_linear_vel_mps;
    double m_rps = LinearMpsToMotorRps(wheel_mps, params_.wheel_diameter_m,
                                       params_.gear_ratio, params_.max_motor_rps);
    const std::size_t board_idx = i / 2;
    const bool inv = (i % 2 == 0) ? params_.boards[board_idx].invert_m0
                                  : params_.boards[board_idx].invert_m1;
    if (inv) {
      m_rps = -m_rps;
    }
    rps[i] = m_rps;
  }

  std::lock_guard<std::mutex> lock(state_mtx_);
  target_motor_rps_ = rps;
  last_cmd_time_s_ = clock_();
}

bool FocBridgeCore::WriteArmBytes(std::size_t board_idx, const uint8_t* data, std::size_t len,
                                  std::string* error, std::uint64_t start_generation) {
  std::lock_guard<std::mutex> tx_lock(tx_mtx_);
  {
    // Checked under tx_mtx_: an E-STOP either queued its stop before this write (abort) or waits
    // for us to finish and queues stop afterwards (stop stays last on the wire).
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (stop_generation_ != start_generation || faulted_) {
      if (error) {
        *error = "arm aborted by concurrent stop or fault";
      }
      return false;
    }
  }
  return WriteBoardBytes(board_idx, data, len, error, true);
}

bool FocBridgeCore::WriteArmCommand(std::size_t board_idx, std::string_view text,
                                   std::string* error, std::uint64_t start_generation) {
  return WriteArmBytes(board_idx, reinterpret_cast<const uint8_t*>(text.data()), text.size(),
                       error, start_generation);
}

bool FocBridgeCore::StopRequested(std::uint64_t start_generation) const {
  std::lock_guard<std::mutex> lock(state_mtx_);
  return stop_generation_ != start_generation || faulted_;
}

bool FocBridgeCore::QueryRoleLocked(std::size_t board_idx,
                                    const std::shared_ptr<SerialIo>& link, std::string* error,
                                    std::uint64_t start_generation) {
  const char* expected = FocRoleName(static_cast<FocBoardRole>(board_idx));
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(kArmRoleTimeoutMs);
  auto next_send = std::chrono::steady_clock::now();
  std::string rx;
  while (std::chrono::steady_clock::now() < deadline) {
    if (std::chrono::steady_clock::now() >= next_send) {
      std::string write_err;
      if (!WriteArmCommand(board_idx, "R\n", &write_err, start_generation)) {
        if (error) {
          *error = write_err;
        }
        return false;
      }
      next_send = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    }
    uint8_t buf[128];
    std::size_t n = 0;
    try {
      n = link->Read(buf, sizeof(buf), kArmReadSliceMs);
    } catch (const std::exception& e) {
      if (error) {
        *error = std::string(expected) + ": role query read failed: " + e.what();
      }
      return false;
    }
    if (n == 0) {
      continue;
    }
    rx.append(reinterpret_cast<const char*>(buf), n);
    std::size_t start = 0;
    std::size_t pos = 0;
    while ((pos = rx.find('\n', start)) != std::string::npos) {
      std::string_view line(rx.data() + start, pos - start);
      start = pos + 1;
      // When binary telemetry is already streaming on re-arm, binary bytes may precede "#ROLE ".
      const std::size_t role_pos = line.find("#ROLE ");
      if (role_pos != std::string_view::npos) {
        line.remove_prefix(role_pos);
      }
      const FocParsedLine parsed = ParseFocLineView(line);
      if (parsed.role_name.empty()) {
        continue;
      }
      if (parsed.role_name != expected) {
        if (error) {
          *error = std::string(expected) + ": role mismatch: got " + parsed.role_name +
                   " expected " + expected;
        }
        return false;
      }
      return true;
    }
    if (start > 0) {
      rx.erase(0, std::min(start, rx.size()));
    }
  }
  if (error) {
    *error = std::string(expected) + ": role query timeout (no #ROLE response)";
  }
  return false;
}

bool FocBridgeCore::WaitForCalOkLocked(std::size_t board_idx,
                                       const std::shared_ptr<SerialIo>& link, int ch,
                                       std::string* error, std::uint64_t start_generation) {
  const std::string ok_prefix = std::string("#M") + std::to_string(ch) + " CAL_OK";
  const std::string ch_prefix = std::string("#M") + std::to_string(ch) + " ";
  const char* role = FocRoleName(static_cast<FocBoardRole>(board_idx));
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(kArmCalTimeoutMs);
  std::string rx;
  while (std::chrono::steady_clock::now() < deadline) {
    if (StopRequested(start_generation)) {
      if (error) {
        *error = "arm aborted by concurrent stop or fault";
      }
      return false;
    }
    uint8_t buf[256];
    std::size_t n = 0;
    try {
      n = link->Read(buf, sizeof(buf), kArmReadSliceMs);
    } catch (const std::exception& e) {
      if (error) {
        *error = std::string(role) + ": calibration read failed: " + e.what();
      }
      return false;
    }
    if (n == 0) {
      continue;
    }
    rx.append(reinterpret_cast<const char*>(buf), n);
    std::size_t start = 0;
    std::size_t pos = 0;
    while ((pos = rx.find('\n', start)) != std::string::npos) {
      const std::string_view line(rx.data() + start, pos - start);
      start = pos + 1;
      if (line.rfind(ok_prefix, 0) == 0) {
        return true;
      }
      const FocParsedLine parsed = ParseFocLineView(line);
      bool failed = parsed.is_fault;
      if (!failed && line.rfind("#ERR", 0) == 0) {
        failed = true;
      }
      if (!failed && line.rfind(ch_prefix, 0) == 0) {
        failed = line.find(" ERR") != std::string_view::npos ||
                 line.find(" CAL_FAIL") != std::string_view::npos ||
                 line.find(" ALIGN_FAIL") != std::string_view::npos;
      }
      if (failed) {
        if (error) {
          *error = std::string(role) + ": calibration failed: " + std::string(line);
        }
        return false;
      }
    }
    if (start > 0) {
      rx.erase(0, std::min(start, rx.size()));
    }
  }
  if (error) {
    *error = std::string(role) + ": calibration timeout on M" + std::to_string(ch);
  }
  return false;
}

bool FocBridgeCore::ArmAll(std::string* error) {
  const std::shared_ptr<const FocTelemetryCallbacks> callbacks =
      std::atomic_load(&telemetry_callbacks_);
  const bool emit_command = callbacks && static_cast<bool>(callbacks->on_command);
  std::vector<PendingCommand> pending_commands;
  auto flush = [&]() { FlushCommandCallbacks(callbacks, pending_commands); };
  ScopeExitGuard<decltype(flush)> command_guard(flush);
  std::lock_guard<std::mutex> arm_lock(arm_mtx_);
  std::uint64_t start_generation = 0;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    faulted_ = false;
    // Disarm before blocking calibration so StepControl cannot stream W during the handshake.
    armed_ = false;
    start_generation = stop_generation_;
  }
  // Wait for any in-flight StepControl batch; it re-checks armed_ and stops after this point.
  {
    std::lock_guard<std::mutex> drain(tx_mtx_);
  }

  char limit_cmd[48];
  const double safe_limit = std::isfinite(params_.current_limit_a) ? params_.current_limit_a : 1.0;
  const double limit = std::clamp(safe_limit, 0.5, 2.5);
  const int limit_len = std::snprintf(limit_cmd, sizeof(limit_cmd), "L %.2f\n", limit);
  const std::string_view limit_view(
      limit_cmd,
      (limit_len > 0) ? static_cast<std::size_t>(std::min<int>(limit_len, sizeof(limit_cmd) - 1))
                      : 0);

  auto fail_arm = [&](const std::string& message) {
    {
      std::lock_guard<std::mutex> lock(state_mtx_);
      faulted_ = true;
    }
    EmergencyStopAll();
    if (error) {
      *error = message;
    }
    return false;
  };

  for (std::size_t i = 0; i < kFocBoardCount; ++i) {
    if (StopRequested(start_generation)) {
      return fail_arm("arm aborted by concurrent stop or fault");
    }
    std::string err;
    const std::shared_ptr<SerialIo> link = EnsureLink(i, &err, true);
    if (!link) {
      return fail_arm(std::string(FocRoleName(static_cast<FocBoardRole>(i))) +
                      ": link unavailable: " + err);
    }
    std::lock_guard<std::mutex> rx_lock(rx_mtx_[i]);
    if (!QueryRoleLocked(i, link, &err, start_generation)) {
      return fail_arm(err);
    }
    if (StopRequested(start_generation)) {
      return fail_arm("arm aborted by concurrent stop or fault");
    }
    if (params_.protocol == FocProtocol::kBinarySlProto) {
      // Clear any latched fault/guard, apply 3S LiPo profile + phase current limit, and
      // activate binary telemetry streaming (idle 0 rps) without triggering blocking NVS calib.
      uint8_t frame[sl_proto::kMaxFrameSize];
      const std::size_t n_clear =
          sl_proto::EncodeEstop(frame, sizeof(frame), bin_tx_seq_[i].fetch_add(1), false, 0);
      if (n_clear == 0 || !WriteArmBytes(i, frame, n_clear, &err, start_generation)) {
        return fail_arm(std::string(FocRoleName(static_cast<FocBoardRole>(i))) +
                        ": binary estop-clear write failed: " + err);
      }
      sl_proto::ConfigCommand cfg;
      cfg.phase_lim_ma = static_cast<uint16_t>(std::lround(limit * 1000.0));
      cfg.bus_lim_ma = 0;       // Keep firmware 3S LiPo profile default bus limit.
      cfg.power_profile = 1;    // sl_cfg::kProfileLiPo3SProd (3S LiPo direct, UVLO 9.9 V).
      cfg.mode_req = sl_proto::kModeAuto;
      const std::size_t n_cfg =
          sl_proto::EncodeConfig(frame, sizeof(frame), bin_tx_seq_[i].fetch_add(1), cfg);
      if (n_cfg == 0 || !WriteArmBytes(i, frame, n_cfg, &err, start_generation)) {
        return fail_arm(std::string(FocRoleName(static_cast<FocBoardRole>(i))) +
                        ": binary config write failed: " + err);
      }
      sl_proto::DualVelCommand idle_cmd;
      const uint8_t idle_seq = bin_tx_seq_[i].fetch_add(1);
      const std::size_t n_idle =
          sl_proto::EncodeDualVel(frame, sizeof(frame), idle_seq, idle_cmd);
      if (n_idle == 0 || !WriteArmBytes(i, frame, n_idle, &err, start_generation)) {
        return fail_arm(std::string(FocRoleName(static_cast<FocBoardRole>(i))) +
                        ": binary idle write failed: " + err);
      }
      if (emit_command) {
        pending_commands.push_back(PendingCommand{i, idle_seq, idle_cmd});
      }
      {
        std::lock_guard<std::mutex> io_lock(io_mtx_[i]);
        bin_decoders_[i].reset();
      }
    } else {
      if (!WriteArmCommand(i, "S\n", &err, start_generation)) {
        return fail_arm(std::string(FocRoleName(static_cast<FocBoardRole>(i))) +
                        ": stop write failed: " + err);
      }
      for (int ch = 0; ch < 2; ++ch) {
        std::string seq;
        seq += "M ";
        seq += (ch == 0) ? '0' : '1';
        seq += "\n";
        seq.append(limit_view);
        seq += "C\n";
        if (!WriteArmCommand(i, seq, &err, start_generation)) {
          return fail_arm(std::string(FocRoleName(static_cast<FocBoardRole>(i))) + ": M" +
                          std::to_string(ch) + " calibration write failed: " + err);
        }
        if (!WaitForCalOkLocked(i, link, ch, &err, start_generation)) {
          return fail_arm(err);
        }
      }
    }
  }

  bool committed = false;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (stop_generation_ == start_generation && !faulted_) {
      target_motor_rps_.fill(0.0);
      last_target_rps_.fill(0.0);
      last_sent_rps_.fill(0.0);
      has_last_sent_rps_ = false;
      armed_ = true;
      armed_at_s_ = clock_();
      last_cmd_time_s_ = armed_at_s_;
      committed = true;
    }
  }
  if (!committed) {
    return fail_arm("arm aborted by concurrent stop or fault");
  }
  return true;
}

void FocBridgeCore::StopAll() {
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    faulted_ = false;
  }
  EmergencyStopAll();
}

double FocBridgeCore::ComputeCooperativeSyncScaleLocked(
    double now_s, const std::array<double, 6>& cmd_rps) const {
  if (!params_.enable_wheel_sync || !std::isfinite(now_s)) {
    return 1.0;
  }
  const double raw_min_scale =
      std::isfinite(params_.sync_slowdown_min_scale) ? params_.sync_slowdown_min_scale : 0.40;
  const double min_scale = std::clamp(raw_min_scale, 0.1, 1.0);
  const double lag_threshold = std::isfinite(params_.sync_lag_threshold_ratio)
                                   ? std::clamp(params_.sync_lag_threshold_ratio, 0.0, 1.0)
                                   : 0.65;
  const double stale_timeout =
      (std::isfinite(params_.sync_stale_timeout_s) && params_.sync_stale_timeout_s > 0.0)
          ? params_.sync_stale_timeout_s
          : 0.5;
  const double min_target_rps = std::isfinite(params_.sync_min_target_rps)
                                    ? std::max(params_.sync_min_target_rps, 1e-3)
                                    : 1.0;
  const bool accel_hold = now_s < sync_accel_hold_until_s_;
  double scale = 1.0;
  for (std::size_t i = 0; i < 6; ++i) {
    if (!has_rx_sample_[i]) {
      continue;
    }
    const double age = now_s - last_rx_time_s_[i];
    if (!std::isfinite(age) || age < 0.0 || age > stale_timeout) {
      continue;
    }
    const double abs_cmd = std::abs(cmd_rps[i]);
    if (!std::isfinite(abs_cmd) || abs_cmd < min_target_rps) {
      continue;
    }
    if (wheel_resyncing_[i]) {
      scale = std::min(scale, min_scale);
      continue;
    }
    if (accel_hold || !has_last_sent_rps_) {
      continue;
    }
    // Ratio is measured against the previous sent command, not the new target: a wheel that
    // correctly followed a scaled-down command must not pin the whole rover at min_scale.
    const double prev_cmd = last_sent_rps_[i];
    const double abs_prev = std::abs(prev_cmd);
    if (!std::isfinite(abs_prev) || abs_prev < min_target_rps || abs_cmd < min_target_rps) {
      continue;
    }
    // Direction reversal is an acceleration transient, not a lag.
    if (cmd_rps[i] * prev_cmd <= 0.0) {
      continue;
    }
    const std::size_t board_idx = i / 2;
    const bool inv = (i % 2 == 0) ? params_.boards[board_idx].invert_m0
                                  : params_.boards[board_idx].invert_m1;
    // cmd_rps[i] is already board-sign-adjusted; measured_motor_rps_[i] is chassis-sign-adjusted.
    const double meas_board_rps = inv ? -measured_motor_rps_[i] : measured_motor_rps_[i];
    const bool same_dir = (cmd_rps[i] > 0.0 && meas_board_rps > 0.0) ||
                          (cmd_rps[i] < 0.0 && meas_board_rps < 0.0);
    const double ratio = same_dir ? (std::abs(meas_board_rps) / abs_prev) : 0.0;
    if (ratio < lag_threshold) {
      scale = std::min(scale, std::clamp(ratio, min_scale, 1.0));
    }
  }
  return scale;
}

void FocBridgeCore::StepControl(double now_s) {
  const std::shared_ptr<const FocTelemetryCallbacks> callbacks =
      std::atomic_load(&telemetry_callbacks_);
  const bool emit_command = callbacks && static_cast<bool>(callbacks->on_command);
  std::vector<PendingCommand> pending_commands;
  auto flush = [&]() { FlushCommandCallbacks(callbacks, pending_commands); };
  ScopeExitGuard<decltype(flush)> command_guard(flush);
  std::array<double, 6> send_rps{};
  std::uint64_t generation = 0;
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (!armed_) {
      return;
    }
    const bool valid_now = std::isfinite(now_s);
    if (valid_now && std::isfinite(params_.arm_settle_s) && params_.arm_settle_s > 0.0 &&
        now_s < armed_at_s_ + params_.arm_settle_s) {
      return;
    }
    const bool valid_timeout =
        std::isfinite(params_.cmd_timeout_s) && params_.cmd_timeout_s > 0.0;
    // Fail-safe to zero velocity if clock or timeout parameter is invalid.
    const bool timed_out =
        !valid_now || !valid_timeout || (now_s >= last_cmd_time_s_ + params_.cmd_timeout_s);
    const std::array<double, 6> raw_target = target_motor_rps_;
    send_rps = timed_out ? std::array<double, 6>{0, 0, 0, 0, 0, 0} : raw_target;
    // Rising target magnitude: hold off lag-based sync while the wheels accelerate to it.
    const double grace =
        std::isfinite(params_.sync_accel_grace_s) && params_.sync_accel_grace_s > 0.0
            ? params_.sync_accel_grace_s
            : 0.0;
    if (!timed_out && valid_now && has_last_sent_rps_) {
      for (std::size_t i = 0; i < 6; ++i) {
        if (std::abs(raw_target[i]) > std::abs(last_target_rps_[i])) {
          sync_accel_hold_until_s_ = now_s + grace;
          break;
        }
      }
    }
    last_sync_scale_ = timed_out ? 1.0 : ComputeCooperativeSyncScaleLocked(now_s, send_rps);
    if (last_sync_scale_ < 1.0) {
      for (double& v : send_rps) {
        v *= last_sync_scale_;
      }
    }
    last_target_rps_ = raw_target;
    generation = stop_generation_;
  }

  std::unique_lock<std::mutex> tx_lock(tx_mtx_);
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    // Re-check after acquiring tx_mtx_: an E-STOP that raced with the state snapshot won.
    if (!armed_ || faulted_ || stop_generation_ != generation) {
      return;
    }
  }

  char cmd[96];
  uint8_t bin_frame[sl_proto::kMaxFrameSize];
  for (std::size_t i = 0; i < kFocBoardCount; ++i) {
    const double r0 = send_rps[i * 2];
    const double r1 = send_rps[i * 2 + 1];
    const double safe_m0 = std::isfinite(r0) ? r0 : 0.0;
    const double safe_m1 = std::isfinite(r1) ? r1 : 0.0;
    bool write_ok = false;
    if (params_.protocol == FocProtocol::kBinarySlProto) {
      sl_proto::DualVelCommand bin_cmd;
      const double clamped_m0 = std::clamp(safe_m0, -300.0, 300.0);
      const double clamped_m1 = std::clamp(safe_m1, -300.0, 300.0);
      bin_cmd.m0_rps_x100 = static_cast<int16_t>(std::lround(clamped_m0 * 100.0));
      bin_cmd.m1_rps_x100 = static_cast<int16_t>(std::lround(clamped_m1 * 100.0));
      const bool moving = (std::abs(clamped_m0) >= 0.01) && (std::abs(clamped_m1) >= 0.01);
      bin_cmd.flags = moving ? static_cast<uint8_t>(sl_proto::kCmdDualVelArm |
                                                    sl_proto::kCmdDualVelProfileLipo)
                             : 0;
      const uint8_t seq = bin_tx_seq_[i].fetch_add(1);
      const std::size_t n =
          sl_proto::EncodeDualVel(bin_frame, sizeof(bin_frame), seq, bin_cmd);
      write_ok = (n > 0) && WriteBoardBytes(i, bin_frame, n);
      if (write_ok && emit_command) {
        pending_commands.push_back(PendingCommand{i, seq, bin_cmd});
      }
    } else {
      const bool moving = std::abs(safe_m0) >= 0.01 && std::abs(safe_m1) >= 0.01;
      const double send_m0 = moving ? safe_m0 : 0.0;
      const double send_m1 = moving ? safe_m1 : 0.0;
      const int n = std::snprintf(cmd, sizeof(cmd), "M 0\nW %.3f\nM 1\nW %.3f\n", send_m0, send_m1);
      const std::string_view cmd_view(
          cmd, (n > 0) ? static_cast<std::size_t>(std::min<int>(n, sizeof(cmd) - 1)) : 0);
      write_ok = WriteBoard(i, cmd_view);
    }
    if (!write_ok) {
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        faulted_ = true;
      }
      tx_lock.unlock();
      EmergencyStopAll();
      return;
    }
  }
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    last_sent_rps_ = send_rps;
    has_last_sent_rps_ = true;
  }
}

bool FocBridgeCore::PollRx(std::size_t board_idx, int timeout_ms, std::string* fault_msg) {
  if (board_idx >= kFocBoardCount) {
    return false;
  }
  std::shared_ptr<SerialIo> link = EnsureLink(board_idx);
  if (!link) {
    return false;
  }

  uint8_t buf[256];
  std::size_t n = 0;
  bool read_failed = false;
  std::string read_error;
  bool saw_fault = false;
  std::string local_fault_text;
  std::vector<FocTelemetrySample> samples;

  const std::shared_ptr<const FocTelemetryCallbacks> callbacks =
      std::atomic_load(&telemetry_callbacks_);
  const bool emit_board_state = callbacks && static_cast<bool>(callbacks->on_board_state);
  const bool emit_debug = callbacks && static_cast<bool>(callbacks->on_debug);
  const bool emit_fault = callbacks && static_cast<bool>(callbacks->on_fault);
  std::vector<PendingBoardState> pending_board_states;
  std::vector<PendingDebug> pending_debugs;
  std::vector<PendingFault> pending_faults;
  auto flush = [&]() {
    FlushTelemetryCallbacks(callbacks, pending_board_states, pending_debugs, pending_faults);
  };
  ScopeExitGuard<decltype(flush)> telemetry_guard(flush);

  {
    // ArmAll holds rx_mtx_[board] for its role/CAL_OK handshake; PollRx waits (<=20 ms read)
    // and never steals those response lines. Release before fault handling to avoid lock cycles.
    std::lock_guard<std::mutex> rx_lock(rx_mtx_[board_idx]);
    try {
      n = link->Read(buf, sizeof(buf), timeout_ms);
    } catch (const std::exception& e) {
      read_failed = true;
      read_error = e.what();
    }
    if (!read_failed && n > 0) {
      bool link_current = false;
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        link_current = (links_[board_idx] == link);
      }
      if (!link_current) {
        return false;
      }
      const std::string expected_role = FocRoleName(static_cast<FocBoardRole>(board_idx));
      std::lock_guard<std::mutex> io_lock(io_mtx_[board_idx]);
      if (params_.protocol == FocProtocol::kBinarySlProto) {
        sl_proto::StreamDecoder& decoder = bin_decoders_[board_idx];
        for (std::size_t idx = 0; idx < n; ++idx) {
          sl_proto::Frame frame;
          if (!decoder.feedByte(buf[idx], &frame)) {
            continue;
          }
          if (frame.type == sl_proto::kFbDualState) {
            sl_proto::DualStateFeedback fb;
            if (!sl_proto::DecodeDualState(frame, &fb)) {
              continue;
            }
            if (emit_board_state) {
              pending_board_states.push_back(PendingBoardState{board_idx, frame.seq, fb});
            }
            if (fb.fault_code != sl_proto::kFaultNone || (fb.m0.st_flags & 0x01) != 0 ||
                (fb.m1.st_flags & 0x01) != 0) {
              saw_fault = true;
              local_fault_text = "#SL_FAULT code=" + std::to_string(fb.fault_code);
              break;
            }
            const sl_proto::DualStateM0 chs[2] = {fb.m0, fb.m1};
            for (int ch = 0; ch < 2; ++ch) {
              FocTelemetrySample sample;
              sample.ch = ch;
              sample.mech_rad = static_cast<double>(chs[ch].wheel_mrad) * 0.001;
              sample.vel_rps = static_cast<double>(chs[ch].vel_rps_x100) * 0.01;
              sample.iq_a = static_cast<double>(chs[ch].iq_ma) * 0.001;
              if ((chs[ch].st_flags & 0x08) != 0) {
                sample.mode = "RESYNC";
              } else if ((chs[ch].st_flags & 0x04) != 0) {
                sample.mode = "CLOSED";
              } else if ((chs[ch].st_flags & 0x10) != 0) {
                sample.mode = "RAMP";
              } else {
                sample.mode = "IDLE";
              }
              samples.push_back(std::move(sample));
            }
          } else if (frame.type == sl_proto::kFbDebug) {
            sl_proto::DebugStateFeedback dbg;
            if (sl_proto::DecodeDebugState(frame, &dbg) && emit_debug) {
              pending_debugs.push_back(PendingDebug{board_idx, frame.seq, dbg});
            }
          } else if (frame.type == sl_proto::kFbFaultEvent) {
            sl_proto::FaultEvent ev;
            if (sl_proto::DecodeFaultEvent(frame, &ev)) {
              if (emit_fault) {
                pending_faults.push_back(PendingFault{board_idx, frame.seq, ev});
              }
              saw_fault = true;
              local_fault_text = "#SL_FAULT ch=" + std::to_string(ev.ch) +
                                 " code=" + std::to_string(ev.fault_code);
              break;
            }
          }
        }
      } else {
        std::string& rx = rx_buffers_[board_idx];
        constexpr std::size_t kMaxRxBufferBytes = 8192;
        if (rx.size() + n > kMaxRxBufferBytes) {
          rx.clear();
        }
        rx.append(reinterpret_cast<const char*>(buf), n);
        std::size_t line_start = 0;
        std::size_t pos = 0;
        while ((pos = rx.find('\n', line_start)) != std::string::npos) {
          const std::string_view line(rx.data() + line_start, pos - line_start);
          line_start = pos + 1;
          const FocParsedLine parsed = ParseFocLineView(line);
          if (!parsed.role_name.empty()) {
            if (parsed.role_name != expected_role) {
              saw_fault = true;
              local_fault_text = "#ROLE mismatch: got " + parsed.role_name + " expected " +
                                 expected_role;
              break;
            }
            continue;
          }
          if (parsed.is_fault) {
            saw_fault = true;
            local_fault_text = parsed.fault_text;
            break;
          } else if (parsed.has_telemetry &&
                     (parsed.telemetry.ch == 0 || parsed.telemetry.ch == 1)) {
            samples.push_back(parsed.telemetry);
          }
        }
        if (line_start > 0 && !rx.empty()) {
          rx.erase(0, std::min(line_start, rx.size()));
        }
      }
    }
  }

  if (read_failed) {
    DropLink(board_idx, link);
    bool was_armed = false;
    {
      std::lock_guard<std::mutex> lock(state_mtx_);
      was_armed = armed_;
      if (was_armed) {
        faulted_ = true;
      }
    }
    if (was_armed) {
      EmergencyStopAll();
      if (fault_msg) {
        *fault_msg = std::string(FocRoleName(static_cast<FocBoardRole>(board_idx))) +
                     " link dropped: " + read_error;
      }
    }
    return false;
  }
  if (n == 0) {
    return true;
  }

  if (!saw_fault && !samples.empty()) {
    std::lock_guard<std::mutex> lock(state_mtx_);
    if (links_[board_idx] != link) {
      return false;
    }
    const double rx_now = clock_();
    for (const auto& t : samples) {
      const std::size_t wheel_idx = board_idx * 2 + static_cast<std::size_t>(t.ch);
      const bool inv = (t.ch == 0) ? params_.boards[board_idx].invert_m0
                                   : params_.boards[board_idx].invert_m1;
      measured_motor_rps_[wheel_idx] = inv ? -t.vel_rps : t.vel_rps;
      last_rx_time_s_[wheel_idx] = rx_now;
      has_rx_sample_[wheel_idx] = true;
      wheel_resyncing_[wheel_idx] = (t.mode == "RESYNC" || t.mode == "ALIGN");
    }
  }

  if (saw_fault) {
    {
      std::lock_guard<std::mutex> lock(state_mtx_);
      faulted_ = true;
    }
    EmergencyStopAll();
    if (fault_msg) {
      *fault_msg = std::string(FocRoleName(static_cast<FocBoardRole>(board_idx))) +
                   " fault: " + local_fault_text;
    }
  }
  return true;
}

bool FocBridgeCore::is_armed() const {
  std::lock_guard<std::mutex> lock(state_mtx_);
  return armed_;
}

bool FocBridgeCore::is_faulted() const {
  std::lock_guard<std::mutex> lock(state_mtx_);
  return faulted_;
}

bool FocBridgeCore::has_fresh_wheel_feedback(double now_s) const {
  std::lock_guard<std::mutex> lock(state_mtx_);
  if (!armed_ || !std::isfinite(now_s)) {
    return false;
  }
  const double stale_timeout =
      (std::isfinite(params_.sync_stale_timeout_s) && params_.sync_stale_timeout_s > 0.0)
          ? params_.sync_stale_timeout_s
          : 0.5;
  for (std::size_t i = 0; i < 6; ++i) {
    if (!has_rx_sample_[i]) {
      continue;
    }
    const double age = now_s - last_rx_time_s_[i];
    if (std::isfinite(age) && age >= 0.0 && age <= stale_timeout) {
      return true;
    }
  }
  return false;
}

std::array<double, 6> FocBridgeCore::target_motor_rps() const {
  std::lock_guard<std::mutex> lock(state_mtx_);
  return target_motor_rps_;
}

std::array<double, 6> FocBridgeCore::measured_wheel_rad_s() const {
  std::lock_guard<std::mutex> lock(state_mtx_);
  std::array<double, 6> out{};
  for (std::size_t i = 0; i < 6; ++i) {
    out[i] = MotorRpsToWheelRadPerSec(measured_motor_rps_[i], params_.gear_ratio);
  }
  return out;
}

double FocBridgeCore::last_sync_scale() const {
  std::lock_guard<std::mutex> lock(state_mtx_);
  return last_sync_scale_;
}

}  // namespace umeonigiri_serial_bridge
