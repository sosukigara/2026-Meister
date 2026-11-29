#pragma once

#include <stdint.h>

namespace meister {
namespace hal {
namespace imu_bno055 {

// Initializes BNO055 in NDOF mode using raw Wire; returns false immediately if absent.
bool begin(uint8_t sda, uint8_t scl, uint8_t addr);

bool ready();

// Reads heading in 0.1 deg (0..3600) and raw CALIB_STAT byte.
bool readYaw(int16_t* yawTenths, uint8_t* calib);

}  // namespace imu_bno055
}  // namespace hal
}  // namespace meister
