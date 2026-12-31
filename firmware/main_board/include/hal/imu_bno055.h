#pragma once

#include <stdint.h>

namespace meister {
namespace hal {
namespace imu_bno055 {

enum class InitStatus : uint8_t {
  kInProgress = 0,
  kReady,
  kFailed,
};

// Starts non-blocking BNO055 NDOF initialization; call pollInit() until kReady or kFailed.
void startInit(uint8_t sda, uint8_t scl, uint8_t addr, uint32_t nowMs);
InitStatus pollInit(uint32_t nowMs);

bool ready();

// Reads Euler attitude in 0.1 deg (CCW yaw 0..3600, signed roll/pitch) and raw CALIB_STAT byte.
bool readEuler(int16_t* yawTenths, int16_t* rollTenths, int16_t* pitchTenths, uint8_t* calib);

// Reads heading in 0.1 deg (0..3600) and raw CALIB_STAT byte.
bool readYaw(int16_t* yawTenths, uint8_t* calib);

}  // namespace imu_bno055
}  // namespace hal
}  // namespace meister
