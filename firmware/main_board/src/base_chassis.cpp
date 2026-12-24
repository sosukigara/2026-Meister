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
      },
      rockerServos_{
          RockerServoImpl(config::kRockerPinsActive[0], proto::kMinRocker, proto::kMaxRocker),
          RockerServoImpl(config::kRockerPinsActive[1], proto::kMinRocker, proto::kMaxRocker),
          RockerServoImpl(config::kRockerPinsActive[2], proto::kMinRocker, proto::kMaxRocker),
          RockerServoImpl(config::kRockerPinsActive[3], proto::kMinRocker, proto::kMaxRocker),
      } {}
#elif MSTE_ENABLE_BUS_SERVO
constexpr uint8_t BaseChassis::kSteerBusFrameIndex[config::kBusSteeringCount];

BaseChassis::BaseChassis()
    : steerBusServos_{
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusSteeringIds[0],
                               proto::kMinSteering, proto::kMaxSteering,
                               config::kBusSteeringDirection[0],
                               config::kBusSteeringOffsetSteps[0],
                               hal::kBusSteerOperatingProfile),
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusSteeringIds[1],
                               proto::kMinSteering, proto::kMaxSteering,
                               config::kBusSteeringDirection[1],
                               config::kBusSteeringOffsetSteps[1],
                               hal::kBusSteerOperatingProfile),
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusSteeringIds[2],
                               proto::kMinSteering, proto::kMaxSteering,
                               config::kBusSteeringDirection[2],
                               config::kBusSteeringOffsetSteps[2],
                               hal::kBusSteerOperatingProfile),
          hal::BusServoChannel(hal::defaultStsBus(), config::kBusSteeringIds[3],
                               proto::kMinSteering, proto::kMaxSteering,
                               config::kBusSteeringDirection[3],
                               config::kBusSteeringOffsetSteps[3],
                               hal::kBusSteerOperatingProfile),
      },
      rockerServos_{
          RockerServoImpl(config::kRockerPinsActive[0], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          RockerServoImpl(config::kRockerPinsActive[1], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          RockerServoImpl(config::kRockerPinsActive[2], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          RockerServoImpl(config::kRockerPinsActive[3], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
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
      },
      rockerServos_{
          RockerServoImpl(config::kRockerPinsActive[0], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          RockerServoImpl(config::kRockerPinsActive[1], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          RockerServoImpl(config::kRockerPinsActive[2], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
          RockerServoImpl(config::kRockerPinsActive[3], proto::kMinRocker, proto::kMaxRocker,
                          static_cast<uint16_t>(config::kServoMinPulseUs),
                          static_cast<uint16_t>(config::kServoMaxPulseUs),
                          config::kServoFreqHz, static_cast<uint8_t>(config::kServoResolution)),
      } {}
#endif

bool BaseChassis::begin() {
  bool ok = true;
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  if (!hal::defaultStsBus().begin(config::kBusBaudActive, config::kBusRxPinActive,
                                  config::kBusTxPinActive, config::kBusDirPinActive,
                                  config::kBusInterFrameGapUsActive)) {
    ok = false;
  }
  for (auto& s : steerBusServos_) {
    if (!s.begin()) {
      ok = false;
    }
  }
#else
  for (auto& s : steerServos_) {
    if (!s.begin()) {
      ok = false;
    }
  }
#endif
  for (auto& r : rockerServos_) {
    if (!r.begin()) {
      ok = false;
    }
  }
  return ok;
}

void BaseChassis::setSteering(const int16_t (&angles)[proto::kNumSteeringServos]) {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  uint8_t ids[config::kBusSteeringCount];
  uint16_t steps[config::kBusSteeringCount];
  size_t readyCount = 0;
  for (size_t i = 0; i < config::kBusSteeringCount; ++i) {
    if (!steerBusServos_[i].ensureReady()) {
      continue;
    }
    ids[readyCount] = steerBusServos_[i].id();
    steps[readyCount] = steerBusServos_[i].angleToSteps(angles[kSteerBusFrameIndex[i]]);
    ++readyCount;
  }
  if (readyCount > 0) {
    hal::defaultStsBus().syncWriteGoalPos(ids, steps, readyCount);
  }
#else
  for (size_t i = 0; i < proto::kNumSteeringServos; ++i) {
    steerServos_[i].setAngleTenths(angles[i]);
  }
#endif
}

void BaseChassis::setRocker(const int16_t (&angles)[proto::kNumRockerAxes]) {
  for (size_t i = 0; i < proto::kNumRockerAxes; ++i) {
    rockerServos_[i].setAngleTenths(angles[i]);
  }
}

void BaseChassis::neutral() {
  // Center steering on failsafe timeout, but hold rocker-bogie posture to avoid tipping on stairs.
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  uint8_t ids[config::kBusSteeringCount];
  uint16_t steps[config::kBusSteeringCount];
  size_t readyCount = 0;
  for (size_t i = 0; i < config::kBusSteeringCount; ++i) {
    if (!steerBusServos_[i].ensureReady()) {
      continue;
    }
    ids[readyCount] = steerBusServos_[i].id();
    steps[readyCount] = steerBusServos_[i].neutralSteps();
    ++readyCount;
  }
  if (readyCount > 0) {
    hal::defaultStsBus().syncWriteGoalPos(ids, steps, readyCount);
  }
#else
  for (auto& s : steerServos_) {
    s.neutral();
  }
#endif
}

void BaseChassis::disableTorque() {
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  // Broadcast torque OFF twice to mitigate single-frame half-duplex UART drops during E-stop.
  for (uint8_t attempt = 0; attempt < 2; ++attempt) {
    hal::defaultStsBus().writeTorqueEnableBroadcast(false);
  }
#elif !defined(MSTE_SERVO_DRIVER_DEBUG)
  for (auto& s : steerServos_) {
    s.disable();
  }
#endif
#if !defined(MSTE_SERVO_DRIVER_DEBUG)
  for (auto& r : rockerServos_) {
    r.disable();
  }
#endif
}

bool BaseChassis::enableTorqueAtPresentPos() {
  bool allOk = true;
#if !defined(MSTE_SERVO_DRIVER_DEBUG) && MSTE_ENABLE_BUS_SERVO
  for (auto& s : steerBusServos_) {
    if (!s.enableTorqueAtPresentPos(config::kBusRespTimeoutUs)) {
      allOk = false;
    }
  }
#elif !defined(MSTE_SERVO_DRIVER_DEBUG)
  for (auto& s : steerServos_) {
    s.resume();
  }
#endif
#if !defined(MSTE_SERVO_DRIVER_DEBUG)
  if (allOk) {
    for (auto& r : rockerServos_) {
      r.resume();
    }
  }
#endif
  return allOk;
}

}  // namespace meister

#endif  // ARDUINO
