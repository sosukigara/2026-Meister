#ifndef FOC_LIMITS_H
#define FOC_LIMITS_H

#include <cmath>
#include <cstdint>

namespace foc {

constexpr float kCurrentLimitDefault = 1.0f;
constexpr float kCurrentLimitMin = 0.1f;
// Strictly below the +/-3.30 A INA240A2 (10 mohm, 50 V/V) ADC clip ceiling.
constexpr float kCurrentLimitMax = 2.5f;

constexpr float kAlignVoltageMin = 0.10f;
// Alignment is blocking with the software guard disarmed; keep 0.40 V <= 2.86 A
// so standstill current stays below the 2.95 A OC trip and 3.30 A INA240A2 clip.
constexpr float kAlignVoltageMax = 0.40f;

constexpr float kOpenLoopVoltageMin = 0.10f;
// 0.40 V / 0.14 ohm ~ 2.86 A max; stays below +/-3.30 A INA240A2 ADC clip ceiling.
constexpr float kOpenLoopVoltageMax = 0.40f;
constexpr float kOpenLoopVoltageWarn = 0.35f;

constexpr float kOpenLoopMaxRps = 5.0f;
// Leaves back-EMF headroom below the ~13.8 rps 12 V plateau to prevent saturation desync.
constexpr float kClosedLoopMaxRps = 12.0f;
constexpr float kMaxAngleRad = 100.0f;

// Speed-aware Vq ceiling for LA8308 KV90 (~0.67 V/rps back-EMF, 0.14 ohm) on 12 V rail:
// bounds standstill fault current while preserving headroom for back-EMF + IR drop at speed.
constexpr float kSafeVoltageBaseV = 2.2f;
constexpr float kSafeVoltagePerRpsV = 0.75f;
constexpr float kSafeVoltageMaxV = 10.5f;

constexpr int kMinPolePairs = 1;
constexpr int kMaxPolePairs = 50;

inline bool validCurrentLimit(float amps) {
  return std::isfinite(amps) && amps >= kCurrentLimitMin && amps <= kCurrentLimitMax;
}

inline bool validAlignVoltage(float volts) {
  return std::isfinite(volts) && volts >= kAlignVoltageMin && volts <= kAlignVoltageMax;
}

inline float clampOpenLoopVoltage(float volts) {
  if (!std::isfinite(volts)) return kOpenLoopVoltageMin;
  if (volts < kOpenLoopVoltageMin) return kOpenLoopVoltageMin;
  if (volts > kOpenLoopVoltageMax) return kOpenLoopVoltageMax;
  return volts;
}

inline float clampSpeedRps(float rps, float limit) {
  if (!std::isfinite(rps) || !std::isfinite(limit) || limit <= 0.0f) return 0.0f;
  if (rps > limit) return limit;
  if (rps < -limit) return -limit;
  return rps;
}

inline float clampAngleRad(float rad) { return clampSpeedRps(rad, kMaxAngleRad); }

inline float safeVoltageLimit(float vel_rps) {
  if (!std::isfinite(vel_rps)) return kSafeVoltageBaseV;
  const float speed = vel_rps >= 0.0f ? vel_rps : -vel_rps;
  const float v = kSafeVoltageBaseV + speed * kSafeVoltagePerRpsV;
  return v > kSafeVoltageMaxV ? kSafeVoltageMaxV : v;
}

constexpr bool validPolePairs(int pairs) {
  return pairs >= kMinPolePairs && pairs <= kMaxPolePairs;
}

// Check float bounds before int cast to avoid UB on large finite values (e.g. 1e10).
inline bool validPolePairsArg(float pairs) {
  return std::isfinite(pairs) && pairs == std::floor(pairs) &&
         pairs >= static_cast<float>(kMinPolePairs) &&
         pairs <= static_cast<float>(kMaxPolePairs);
}

// Wrap-safe cooldown check that also avoids 24.85-day half-rollover false activation.
inline bool cooldownActive(bool& active, uint32_t now_ms, uint32_t since_ms,
                           uint32_t duration_ms) {
  if (!active) return false;
  if (static_cast<uint32_t>(now_ms - since_ms) >= duration_ms) {
    active = false;
    return false;
  }
  return true;
}

constexpr bool timeoutElapsed(uint32_t now_ms, uint32_t since_ms, uint32_t timeout_ms) {
  return static_cast<uint32_t>(now_ms - since_ms) > timeout_ms;
}

// Ripple-free Clarke phase current magnitude (2/sqrt(3) * sqrt(ia^2 + ia*ib + ib^2)).
// Returns INFINITY on non-finite input so OC protection fails safe.
inline float clarkePhaseCurrentAmps(float ia, float ib) {
  if (!std::isfinite(ia) || !std::isfinite(ib)) return INFINITY;
  const float sq = ia * ia + ia * ib + ib * ib;
  if (!(sq >= 0.0f) || !std::isfinite(sq)) return INFINITY;
  return 1.1547005f * std::sqrt(sq);
}

// Leaky integrator debounce: prevents 6th-harmonic ripple dips from resetting OC timers.
struct LeakyDebounce {
  uint32_t accum_ms = 0;
  uint32_t last_ms = 0;
  bool initialized = false;

  void reset() {
    accum_ms = 0;
    initialized = false;
  }

  bool update(uint32_t now_ms, bool active, uint32_t trip_ms) {
    if (!initialized) {
      last_ms = now_ms;
      initialized = true;
      if (trip_ms == 0u && active) return true;
      return false;
    }
    const uint32_t dt = static_cast<uint32_t>(now_ms - last_ms);
    last_ms = now_ms;
    // Ignore backwards timestamp jumps rather than injecting a 100 ms false pulse.
    const uint32_t step = (dt > 0x80000000u) ? 0u : (dt > 100u ? 100u : dt);
    if (active) {
      if (trip_ms == 0u) return true;
      if (accum_ms >= trip_ms || step >= (trip_ms - accum_ms)) {
        accum_ms = trip_ms;
      } else {
        accum_ms += step;
      }
      return accum_ms >= trip_ms;
    }
    accum_ms = (accum_ms > step) ? (accum_ms - step) : 0u;
    return false;
  }
};

}  // namespace foc

#endif  // FOC_LIMITS_H
