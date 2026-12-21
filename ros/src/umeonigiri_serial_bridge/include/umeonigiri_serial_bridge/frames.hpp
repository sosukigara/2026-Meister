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

template <typename Array>
Array Uniform(int16_t v) {
  Array a{};
  a.fill(v);
  return a;
}

/// Protocol v2 encoders; `seq` is the caller-owned rolling sequence number.
size_t EncodeSteering(uint8_t* buf, std::size_t cap, uint8_t seq, const SteeringArray& tenths);
size_t EncodeArm(uint8_t* buf, std::size_t cap, uint8_t seq, const ArmArray& tenths);
size_t EncodeGripper(uint8_t* buf, std::size_t cap, uint8_t seq, uint8_t cmd,
                     int16_t angleTenths = 0);
size_t EncodeRocker(uint8_t* buf, std::size_t cap, uint8_t seq, const RockerArray& tenths);
size_t EncodeEstop(uint8_t* buf, std::size_t cap, uint8_t seq, bool engage,
                   uint8_t sourceMask = meister::proto::kEstopSourceOperator);
size_t EncodeHeartbeat(uint8_t* buf, std::size_t cap, uint8_t seq, uint32_t uptimeMs,
                       uint8_t flags = 0);

}  // namespace umeonigiri_serial_bridge
