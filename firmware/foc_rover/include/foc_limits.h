#ifndef FOC_LIMITS_H
#define FOC_LIMITS_H

#include <cmath>
#include <cstdint>

namespace foc {

constexpr float kCurrentLimitDefault = 1.0f;
constexpr float kCurrentLimitMin = 0.1f;
// Hard 33% safety margin below the 6 A/ch MOSFET burnout threshold.
constexpr float kCurrentLimitMax = 4.0f;

constexpr float kAlignVoltageMin = 0.10f;
constexpr float kAlignVoltageMax = 0.50f;

constexpr float kOpenLoopVoltageMin = 0.10f;
// 0.50 V / 0.14 ohm ~ 3.57 A max; keeps open-loop well below 6 A burnout.
constexpr float kOpenLoopVoltageMax = 0.50f;
constexpr float kOpenLoopVoltageWarn = 0.40f;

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
  if (!std::isfinite(rps)) return 0.0f;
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

// Signed wrap-safe comparisons for ~49.7-day millis() rollover.
constexpr bool cooldownActive(uint32_t now_ms, uint32_t until_ms) {
  return static_cast<int32_t>(now_ms - until_ms) < 0;
}

constexpr bool timeoutElapsed(uint32_t now_ms, uint32_t since_ms, uint32_t timeout_ms) {
  return static_cast<uint32_t>(now_ms - since_ms) > timeout_ms;
}

}  // namespace foc

#endif  // FOC_LIMITS_H
