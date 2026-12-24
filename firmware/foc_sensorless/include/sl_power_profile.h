#ifndef SL_POWER_PROFILE_H
#define SL_POWER_PROFILE_H

#include <cstdint>

namespace sl_cfg {

// Hardware electrical limits shared by every profile (INA240A2 +/-3.3 A clip ceiling).
constexpr float kHardwarePhaseClipA = 3.30f;
constexpr float kAbsolutePhaseLimitA = 2.50f;
constexpr float kAbsoluteOcTripA = 2.95f;
constexpr float kAbsoluteHardOcTripA = 3.10f;
// Combined M0+M1 board current (sum of both phase peaks) guard, matches foc_rover.
constexpr float kTotalBoardOcTripA = 5.80f;
constexpr uint32_t kTotalBoardOcTripMs = 100;

struct PowerProfile {
  const char* name;
  float max_bus_current_a;
  float phase_current_limit_a;
  float oc_trip_a;
  float hard_oc_trip_a;
  float vin_foldback_start_v;
  float vin_foldback_full_v;
  float vin_foldback_min_scale;
  float vin_uvlo_trip_v;
  uint32_t vin_uvlo_ms;
  float vin_ovp_foldback_v;
  float vin_ovp_hard_v;
  uint32_t vin_ovp_ms;
  float decel_slew_rad_s2;
};

// Bench: 12 V / 6 A constant-current supply. 6 wheels x 0.85 A = 5.1 A < 6 A.
constexpr PowerProfile kProfileBench12V6A{
    "BENCH_12V_6A",
    0.85f,
    2.00f,
    2.95f,
    3.10f,
    10.8f,
    9.5f,
    0.30f,
    9.0f,
    500,
    13.0f,
    14.2f,
    50,
    35.0f,
};

// Production: 3S LiPo direct (9.9-12.6 V). UVLO at 3.30 V/cell prevents over-discharge.
constexpr PowerProfile kProfileLiPo3SProd{
    "LIPO_3S_PROD",
    2.00f,
    2.40f,
    2.95f,
    3.10f,
    10.5f,
    10.0f,
    0.25f,
    9.9f,
    300,
    13.2f,
    14.5f,
    50,
    55.0f,
};

inline constexpr PowerProfile ProfileByCode(uint8_t code) {
  return (code == 1) ? kProfileLiPo3SProd : kProfileBench12V6A;
}

inline constexpr float ClampPhaseLimit(float requested) {
  if (!(requested > 0.0f)) return 0.0f;
  return requested > kAbsolutePhaseLimitA ? kAbsolutePhaseLimitA : requested;
}

inline constexpr float ClampOcTrip(float requested) {
  if (!(requested > 0.0f)) return kAbsoluteOcTripA;
  return requested > kAbsoluteOcTripA ? kAbsoluteOcTripA : requested;
}

}  // namespace sl_cfg

#endif  // SL_POWER_PROFILE_H
