#ifdef ARDUINO

#include "base_chassis.h"

#include <Arduino.h>

#include "meister_config.h"

namespace meister {

#if defined(MSTE_SERVO_DRIVER_DEBUG)
BaseChassis::BaseChassis()
    : steerServos_{
          SteerServoImpl(config::kSteerPinsActive[0], proto::kMinSteering, proto::kMaxSteering),
          SteerServoImpl(config::kSteerPinsActive[1], proto::kMinSteering, proto::kMaxSteering),
          SteerServoImpl(config::kSteerPinsActive[2], proto::kMinSteering, proto::kMaxSteering),
          SteerServoImpl(config::kSteerPinsActive[3], proto::kMinSteering, proto::kMaxSteering),
          SteerServoImpl(config::kSteerPinsActive[4], proto::kMinSteering, proto::kMaxSteering),
          SteerServoImpl(config::kSteerPinsActive[5], proto::kMinSteering, proto::kMaxSteering),
      } {}
#else
BaseChassis::BaseChassis()
    : steerServos_{
          SteerServoImpl(config::kSteerPinsActive[0], proto::kMinSteering, proto::kMaxSteering,
                         static_cast<uint16_t>(config::kServoMinPulseUs),
                         static_cast<uint16_t>(config::kServoMaxPulseUs),
                         config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          SteerServoImpl(config::kSteerPinsActive[1], proto::kMinSteering, proto::kMaxSteering,
                         static_cast<uint16_t>(config::kServoMinPulseUs),
                         static_cast<uint16_t>(config::kServoMaxPulseUs),
                         config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          SteerServoImpl(config::kSteerPinsActive[2], proto::kMinSteering, proto::kMaxSteering,
                         static_cast<uint16_t>(config::kServoMinPulseUs),
                         static_cast<uint16_t>(config::kServoMaxPulseUs),
                         config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          SteerServoImpl(config::kSteerPinsActive[3], proto::kMinSteering, proto::kMaxSteering,
                         static_cast<uint16_t>(config::kServoMinPulseUs),
                         static_cast<uint16_t>(config::kServoMaxPulseUs),
                         config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          SteerServoImpl(config::kSteerPinsActive[4], proto::kMinSteering, proto::kMaxSteering,
                         static_cast<uint16_t>(config::kServoMinPulseUs),
                         static_cast<uint16_t>(config::kServoMaxPulseUs),
                         config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          SteerServoImpl(config::kSteerPinsActive[5], proto::kMinSteering, proto::kMaxSteering,
                         static_cast<uint16_t>(config::kServoMinPulseUs),
                         static_cast<uint16_t>(config::kServoMaxPulseUs),
                         config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
      } {}
#endif

bool BaseChassis::begin() {
  bool ok = true;
  for (auto& s : steerServos_) {
    if (!s.begin()) {
      ok = false;
    }
  }
  return ok;
}

void BaseChassis::setSteering(const int16_t (&angles)[proto::kNumSteeringServos]) {
  for (size_t i = 0; i < proto::kNumSteeringServos; ++i) {
    steerServos_[i].setAngleTenths(angles[i]);
  }
}

void BaseChassis::neutral() {
  for (auto& s : steerServos_) {
    s.neutral();
  }
}

}  // namespace meister

#endif  // ARDUINO
