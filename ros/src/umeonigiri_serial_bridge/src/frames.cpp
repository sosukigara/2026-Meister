#include "umeonigiri_serial_bridge/frames.hpp"

#include <algorithm>

namespace umeonigiri_serial_bridge {
namespace {

template <std::size_t N>
void ClampAll(std::array<int16_t, N>* values, int16_t lo, int16_t hi) {
  for (auto& v : *values) {
    v = std::clamp(v, lo, hi);
  }
}

template <std::size_t N>
void CopyChannels(const std::array<int16_t, N>& src, int16_t (&dst)[N]) {
  std::copy(src.begin(), src.end(), dst);
}

}  // namespace

size_t EncodeSteering(uint8_t* buf, std::size_t cap, uint8_t seq,
                      const SteeringArray& tenths) {
  SteeringArray clamped = tenths;
  ClampAll(&clamped, meister::proto::kMinSteering, meister::proto::kMaxSteering);
  int16_t channels[kSteerChannels];
  CopyChannels(clamped, channels);
  return meister::proto::EncodeSteeringAngle(buf, cap, seq, channels);
}

size_t EncodeArm(uint8_t* buf, std::size_t cap, uint8_t seq, const ArmArray& tenths) {
  ArmArray clamped = tenths;
  ClampAll(&clamped, meister::config::kMinArmAngle, meister::config::kMaxArmAngle);
  if (clamped.size() > 1) {
    clamped[1] = std::clamp(clamped[1], meister::config::kMinShoulder,
                            meister::config::kMaxShoulder);
  }
  int16_t channels[kArmChannels];
  CopyChannels(clamped, channels);
  return meister::proto::EncodeArmAngle(buf, cap, seq, channels);
}

size_t EncodeGripper(uint8_t* buf, std::size_t cap, uint8_t seq, uint8_t cmd,
                     int16_t angleTenths) {
  const uint8_t safe = std::min<uint8_t>(cmd, static_cast<uint8_t>(meister::proto::kGripperAngle));
  const int16_t safeAngle = std::clamp(angleTenths, meister::config::kMinGripper,
                                       meister::config::kMaxGripper);
  return meister::proto::EncodeGripper(
      buf, cap, seq, static_cast<meister::proto::GripperCommand>(safe), safeAngle);
}

size_t EncodeRocker(uint8_t* buf, std::size_t cap, uint8_t seq, const RockerArray& tenths) {
  RockerArray clamped = tenths;
  ClampAll(&clamped, meister::proto::kMinRocker, meister::proto::kMaxRocker);
  int16_t channels[kRockerChannels];
  CopyChannels(clamped, channels);
  return meister::proto::EncodeRockerAngle(buf, cap, seq, channels);
}

size_t EncodeEstop(uint8_t* buf, std::size_t cap, uint8_t seq, bool engage,
                   uint8_t sourceMask) {
  return meister::proto::EncodeEstop(buf, cap, seq, engage, sourceMask);
}

size_t EncodeHeartbeat(uint8_t* buf, std::size_t cap, uint8_t seq, uint32_t uptimeMs,
                       uint8_t flags) {
  return meister::proto::EncodeHeartbeat(buf, cap, seq, uptimeMs, flags);
}

}  // namespace umeonigiri_serial_bridge
