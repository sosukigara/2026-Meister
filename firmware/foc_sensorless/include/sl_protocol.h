#ifndef SL_PROTOCOL_H
#define SL_PROTOCOL_H

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sl_proto {

// FOC binary protocol: [0xAA][0x55][TypeId][Seq][Payload...][CRC-8/MAXIM]
// CRC covers TypeId, Seq, Payload (bytes 2..frameSize-2).
constexpr uint8_t kHeader0 = 0xAA;
constexpr uint8_t kHeader1 = 0x55;

enum TypeId : uint8_t {
  kTypeUnknown   = 0x00,
  kCmdDualVel    = 0x01,
  kCmdConfig     = 0x02,
  kCmdEstop      = 0x03,
  kCmdCalib      = 0x04,
  kFbDualState   = 0x81,
  kFbFaultEvent  = 0x82,
  kFbCalibAck    = 0x83,
  kFbDebug       = 0x84,
};

constexpr uint16_t kCmdDualVelArm = 0x0001;
constexpr uint16_t kCmdDualVelSync = 0x0002;
constexpr uint16_t kCmdDualVelProfileLipo = 0x0004;

constexpr uint8_t kModeAuto = 0;
constexpr uint8_t kModePlanB = 1;

enum CalibOp : uint8_t {
  kCalibCurrentSense = 1,
  kCalibStep2 = 2,
  kCalibIdFlux = 3,
  kCalibSaveNvs = 4,
};

enum FaultCode : uint8_t {
  kFaultNone = 0,
  kFaultOverCurrent = 1,
  kFaultVoltage = 2,
  kFaultThermalI2t = 3,
  kFaultStall = 4,
  kFaultWatchdog = 5,
  kFaultCalibration = 6,
  kFaultExternal = 7,
  kFaultSensor = 8,
};

constexpr size_t kPayloadDualVel   = 5;
constexpr size_t kPayloadConfig    = 6;
constexpr size_t kPayloadEstop     = 2;
constexpr size_t kPayloadCalib     = 2;
constexpr size_t kPayloadDualState = 29;
constexpr size_t kPayloadFault     = 10;
constexpr size_t kPayloadCalibAck  = 11;
constexpr size_t kPayloadDebug     = 100;

constexpr size_t kMaxPayloadSize = kPayloadDebug;
constexpr size_t kMaxFrameSize   = 2 + 1 + 1 + kMaxPayloadSize + 1;  // 105

inline bool calibrationMaskIncludes(uint8_t mask, uint8_t channel) {
  return channel < 2 && (mask & static_cast<uint8_t>(1U << channel)) != 0;
}

inline int16_t roundToI16Saturated(float value) {
  if (!std::isfinite(value)) return 0;
  const float rounded = std::round(value);
  if (rounded <= -32768.0f) return -32768;
  if (rounded >= 32767.0f) return 32767;
  return static_cast<int16_t>(rounded);
}

inline uint16_t roundToU16Saturated(float value) {
  if (!std::isfinite(value)) return 0;
  const float rounded = std::round(value);
  if (rounded <= 0.0f) return 0;
  if (rounded >= 65535.0f) return 65535;
  return static_cast<uint16_t>(rounded);
}

inline uint16_t scaledToMilliSaturated(float value) {
  if (!(value > 0.0f)) {
    return 0;
  }
  const float scaled = value * 1000.0f;
  return (scaled >= 65535.0f) ? 65535u : static_cast<uint16_t>(scaled);
}

inline uint16_t ampsToMilliampsSaturated(float amps) {
  return scaledToMilliSaturated(amps);
}

inline uint16_t addChannelCurrentMilliamps(uint16_t accumulated_ma, float channel_amps) {
  const uint32_t total = static_cast<uint32_t>(accumulated_ma) +
                         static_cast<uint32_t>(ampsToMilliampsSaturated(channel_amps));
  return (total > 65535u) ? 65535u : static_cast<uint16_t>(total);
}

inline constexpr size_t PayloadSize(TypeId t) {
  switch (t) {
    case kCmdDualVel:   return kPayloadDualVel;
    case kCmdConfig:    return kPayloadConfig;
    case kCmdEstop:     return kPayloadEstop;
    case kCmdCalib:     return kPayloadCalib;
    case kFbDualState:  return kPayloadDualState;
    case kFbFaultEvent: return kPayloadFault;
    case kFbCalibAck:   return kPayloadCalibAck;
    case kFbDebug:      return kPayloadDebug;
    default:            return 0;
  }
}

inline constexpr size_t FrameSize(TypeId t) {
  return 2 + 1 + 1 + PayloadSize(t) + 1;
}

struct Frame {
  TypeId type = kTypeUnknown;
  uint8_t seq = 0;
  uint8_t payload[kMaxPayloadSize] = {};
  size_t payloadSize = 0;
  size_t frameSize = 0;
};

struct DualVelCommand {
  int16_t m0_rps_x100 = 0;
  int16_t m1_rps_x100 = 0;
  uint8_t flags = 0;
};

struct ConfigCommand {
  uint16_t phase_lim_ma = 2000;
  uint16_t bus_lim_ma = 850;
  uint8_t power_profile = 0;
  uint8_t mode_req = kModeAuto;
};

struct DualStateM0 {
  int32_t wheel_mrad = 0;
  int16_t vel_rps_x100 = 0;
  int16_t iq_ma = 0;
  int16_t id_ma = 0;
  uint8_t st_flags = 0;
};

struct DualStateFeedback {
  DualStateM0 m0;
  DualStateM0 m1;
  uint16_t vin_mv = 0;
  uint16_t ibus_ma = 0;
  uint8_t thermal_pct = 0;
  uint8_t fault_code = 0;
  uint8_t rx_crc_err = 0;
};

struct FaultEvent {
  uint8_t ch = 0;
  uint8_t fault_code = 0;
  uint16_t peak_ma = 0;
  uint16_t vin_mv = 0;
  uint32_t uptime_ms = 0;
};

struct CalibAck {
  uint8_t op = 0;
  uint8_t ch = 0;
  uint8_t status = 0;
  int32_t val0_x1000 = 0;
  int32_t val1_x1000 = 0;
};

struct DebugChannel {
  int16_t vel_cmd_rps_x100 = 0;
  int16_t vel_obs_rps_x100 = 0;
  int16_t vq_mv = 0;
  int16_t vd_mv = 0;
  int16_t iq_cmd_ma = 0;
  int16_t id_cmd_ma = 0;
  int16_t iq_ma = 0;
  int16_t id_ma = 0;
  uint16_t ilim_ma = 0;
  uint16_t peak_ma = 0;
  int16_t integrator_ma = 0;
  int16_t outer_trim_rps_x100 = 0;
  int16_t phase_err_cdeg = 0;
  uint16_t as5600_raw = 0;
  uint16_t flux_permille = 0;
  int16_t disturb_d_mv = 0;
  uint16_t theta_flux_cdeg = 0;
  uint8_t state = 0;
  uint8_t flags = 0;
  uint8_t resync_count = 0;
  uint8_t fault_reason = 0;
};

struct DebugStateFeedback {
  DebugChannel ch[2];
  uint32_t uptime_ms = 0;
  uint16_t loop_foc_hz_x10 = 0;
  uint16_t rx_crc_err = 0;
  uint16_t tx_drop = 0;
  uint8_t guard_tripped = 0;
  uint8_t fault_code = 0;
  uint16_t as5600_stats[6] = {};
};

uint8_t Crc8Maxim(const uint8_t* data, size_t len);
bool CheckChecksum(const uint8_t* frame, size_t frameSize);

size_t EncodeDualVel(uint8_t* buf, size_t cap, uint8_t seq, const DualVelCommand& cmd);
size_t EncodeConfig(uint8_t* buf, size_t cap, uint8_t seq, const ConfigCommand& cmd);
size_t EncodeEstop(uint8_t* buf, size_t cap, uint8_t seq, bool engage, uint8_t reason);
size_t EncodeCalib(uint8_t* buf, size_t cap, uint8_t seq, CalibOp op, uint8_t ch_mask = 0x03);
size_t EncodeDualState(uint8_t* buf, size_t cap, uint8_t seq, const DualStateFeedback& fb);
size_t EncodeFaultEvent(uint8_t* buf, size_t cap, uint8_t seq, const FaultEvent& ev);
size_t EncodeCalibAck(uint8_t* buf, size_t cap, uint8_t seq, const CalibAck& ack);
size_t EncodeDebugState(uint8_t* buf, size_t cap, uint8_t seq, const DebugStateFeedback& fb);

bool DecodeDualVel(const Frame& f, DualVelCommand* out);
bool DecodeConfig(const Frame& f, ConfigCommand* out);
bool DecodeEstop(const Frame& f, bool* engage, uint8_t* reason);
bool DecodeCalib(const Frame& f, CalibOp* op, uint8_t* ch_mask);
bool DecodeDualState(const Frame& f, DualStateFeedback* out);
bool DecodeFaultEvent(const Frame& f, FaultEvent* out);
bool DecodeCalibAck(const Frame& f, CalibAck* out);
bool DecodeDebugState(const Frame& f, DebugStateFeedback* out);

bool ParseFrame(const uint8_t* data, size_t len, Frame* out);

int16_t FrameGetI16(const Frame& f, size_t off);
uint16_t FrameGetU16(const Frame& f, size_t off);
uint32_t FrameGetU32(const Frame& f, size_t off);
uint8_t FrameGetU8(const Frame& f, size_t off);

class StreamDecoder {
 public:
  bool feedByte(uint8_t byte, Frame* out);
  uint32_t errorCount() const { return errorCount_; }
  void reset();
  /// True while a partial frame is buffered (a stray 0xAA must not latch binary mode).
  bool inFrame() const { return len_ > 0; }
  std::size_t bufferedBytes() const { return len_; }

 private:
  void incrementError();
  void resync();

  uint8_t buf_[kMaxFrameSize] = {};
  size_t len_ = 0;
  uint32_t errorCount_ = 0;
};

}  // namespace sl_proto

#endif  // SL_PROTOCOL_H
