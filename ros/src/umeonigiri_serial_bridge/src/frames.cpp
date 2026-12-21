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

size_t EncodeSteering(uint8_t* buf, std::size_t cap, const SteeringArray& tenths) {
  SteeringArray clamped = tenths;
  ClampAll(&clamped, meister::proto::kMinSteering, meister::proto::kMaxSteering);
  int16_t channels[kSteerChannels];
  CopyChannels(clamped, channels);
  return meister::proto::EncodeSteeringAngle(buf, cap, channels);
}

size_t EncodeVelocity(uint8_t* buf, std::size_t cap, const VelocityArray& permille) {
  VelocityArray clamped = permille;
  ClampAll(&clamped, meister::proto::kMinVelocity, meister::proto::kMaxVelocity);
  int16_t channels[kDriveChannels];
  CopyChannels(clamped, channels);
  return meister::proto::EncodeMotorVelocity(buf, cap, channels);
}

size_t EncodeArm(uint8_t* buf, std::size_t cap, const ArmArray& tenths) {
  ArmArray clamped = tenths;
  // Use kMinArmAngle/kMaxArmAngle for 360-deg bus joints and kMinShoulder/kMaxShoulder for J2.
  ClampAll(&clamped, meister::config::kMinArmAngle, meister::config::kMaxArmAngle);
  if (clamped.size() > 1) {
    clamped[1] = std::clamp(clamped[1], meister::config::kMinShoulder,
                            meister::config::kMaxShoulder);
  }
  int16_t channels[kArmChannels];
  CopyChannels(clamped, channels);
  return meister::proto::EncodeArmAngle(buf, cap, channels);
}

size_t EncodeGripper(uint8_t* buf, std::size_t cap, uint8_t cmd) {
  const auto value = static_cast<meister::proto::GripperCommand>(std::clamp<int>(cmd, 0, 2));
  return meister::proto::EncodeGripper(buf, cap, value);
}

size_t EncodeRocker(uint8_t* buf, std::size_t cap, const RockerArray& tenths) {
  RockerArray clamped = tenths;
  ClampAll(&clamped, meister::proto::kMinRocker, meister::proto::kMaxRocker);
  int16_t channels[kRockerChannels];
  CopyChannels(clamped, channels);
  return meister::proto::EncodeRockerAngle(buf, cap, channels);
}

size_t EncodeEstop(uint8_t* buf, std::size_t cap, bool engage) {
  return meister::proto::EncodeEstop(buf, cap, engage ? 1 : 0);
}

}  // namespace umeonigiri_serial_bridge
