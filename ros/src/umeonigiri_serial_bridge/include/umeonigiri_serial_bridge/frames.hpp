#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "meister_protocol.h"

namespace umeonigiri_serial_bridge {

constexpr std::size_t kDriveChannels = meister::proto::kNumDriveMotors;
constexpr std::size_t kSteerChannels = meister::proto::kNumSteeringServos;
constexpr std::size_t kArmChannels = meister::proto::kNumArmServos;
constexpr std::size_t kRockerChannels = meister::proto::kNumRockerAxes;

using VelocityArray = std::array<int16_t, kDriveChannels>;
using SteeringArray = std::array<int16_t, kSteerChannels>;
using ArmArray = std::array<int16_t, kArmChannels>;
using RockerArray = std::array<int16_t, kRockerChannels>;

/// Fill all channels with the same value (uniform 6W broadcast).
template <typename Array>
Array Uniform(int16_t v) {
  Array a{};
  a.fill(v);
  return a;
}

/// Encode command frames clamped to firmware limits; returns 0 if buffer is too small.
size_t EncodeSteering(uint8_t* buf, std::size_t cap, const SteeringArray& tenths);
size_t EncodeVelocity(uint8_t* buf, std::size_t cap, const VelocityArray& permille);
size_t EncodeArm(uint8_t* buf, std::size_t cap, const ArmArray& tenths);
size_t EncodeGripper(uint8_t* buf, std::size_t cap, uint8_t cmd);
size_t EncodeRocker(uint8_t* buf, std::size_t cap, const RockerArray& tenths);
size_t EncodeEstop(uint8_t* buf, std::size_t cap, bool engage);

}  // namespace umeonigiri_serial_bridge
