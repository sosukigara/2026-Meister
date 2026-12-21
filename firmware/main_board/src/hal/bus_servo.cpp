#ifdef ARDUINO

#include "hal/bus_servo.h"

#include <Arduino.h>

#include "hal/bus_protocol.h"
#include "hal/feetech_sts_registers.h"

namespace meister {
namespace hal {

bool StsBus::begin(uint32_t baud, int8_t rxPin, int8_t txPin, int8_t dirPin,
                   uint32_t interFrameGapUs) {
  if (ready_) {
    return true;
  }
  if (baud == 0 || rxPin < 0 || txPin < 0) {
    return false;
  }
  dirPin_ = dirPin;
  interFrameGapUs_ = interFrameGapUs;
  if (dirPin_ >= 0) {
    pinMode(static_cast<uint8_t>(dirPin_), OUTPUT);
    digitalWrite(static_cast<uint8_t>(dirPin_), LOW);
  }
  Serial1.begin(baud, SERIAL_8N1, rxPin, txPin);
  ready_ = true;
  return true;
}

bool StsBus::sendPacket(const uint8_t* data, size_t len) {
  if (!ready_ || data == nullptr || len == 0) {
    return false;
  }
  if (dirPin_ >= 0) {
    digitalWrite(static_cast<uint8_t>(dirPin_), HIGH);
  }
  const size_t written = Serial1.write(data, len);
  Serial1.flush();
  if (dirPin_ >= 0) {
    digitalWrite(static_cast<uint8_t>(dirPin_), LOW);
  }
  if (interFrameGapUs_ > 0) {
    delayMicroseconds(interFrameGapUs_);
  }
  return written == len;
}

bool StsBus::writeTorqueEnable(uint8_t id, bool enable) {
  uint8_t pkt[16];
  const uint8_t val = enable ? feetech::reg::kTorqueOn : feetech::reg::kTorqueOff;
  const size_t n = bus::BuildWrite(pkt, sizeof(pkt), id,
                                   feetech::reg::eprom::kTorqueEnable, &val, 1,
                                   feetech::kEndianness);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure();
    return false;
  }
  return true;
}

bool StsBus::writeMotionProfile(uint8_t id, uint16_t speedStepsPerSec, uint8_t accel) {
  uint8_t pkt[16];
  const size_t nAcc = bus::BuildWrite(pkt, sizeof(pkt), id,
                                      feetech::reg::eprom::kAcceleration, &accel, 1,
                                      feetech::kEndianness);
  const bool accOk = (nAcc > 0) && sendPacket(pkt, nAcc);
  uint8_t spd[2];
  bus::SplitWord(speedStepsPerSec, spd, feetech::kEndianness);
  const size_t nSpd = bus::BuildWrite(pkt, sizeof(pkt), id,
                                      feetech::reg::eprom::kGoalSpeed, spd, 2,
                                      bus::Endianness::kLittle);
  const bool spdOk = (nSpd > 0) && sendPacket(pkt, nSpd);
  if (!accOk || !spdOk) {
    recordFailure();
    return false;
  }
  return true;
}

bool StsBus::writeGoalPos(uint8_t id, uint16_t steps) {
  uint8_t data[2];
  bus::SplitWord(steps, data, feetech::kEndianness);
  uint8_t pkt[16];
  // data[] is already in wire byte order from SplitWord; pass kLittle so BuildWrite does not swap a second time.
  const size_t n = bus::BuildWrite(pkt, sizeof(pkt), id,
                                   feetech::reg::eprom::kGoalPosL, data, 2,
                                   bus::Endianness::kLittle);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure();
    return false;
  }
  return true;
}

bool StsBus::syncWriteGoalPos(const uint8_t* ids, const uint16_t* steps,
                              size_t count) {
  uint8_t pkt[feetech::kMaxPacketSize];
  const size_t n = bus::BuildSyncWrite(
      pkt, sizeof(pkt), feetech::reg::eprom::kGoalPosL, ids, steps, count);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure();
    return false;
  }
  return true;
}

bool StsBus::readPresentPos(uint8_t id, uint16_t* outSteps, uint32_t timeoutUs) {
  if (!ready_ || outSteps == nullptr) {
    return false;
  }
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  uint8_t pkt[16];
  const size_t n = bus::BuildRead(pkt, sizeof(pkt), id,
                                  feetech::reg::sram::kPresentPosL, 2);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure();
    return false;
  }
  // Buffer candidate echo bytes; only discard if all n bytes match the TX packet exactly.
  // If divergence occurs mid-way (e.g. adapter suppresses echo so Status header arrives first),
  // replay the buffered bytes into StatusParser instead of swallowing the Status frame.
  uint8_t echoBuf[16];
  size_t echoMatched = 0;
  bool echoDone = (dirPin_ >= 0);
  bus::StatusParser parser;
  const uint32_t start = micros();
  while (micros() - start < timeoutUs) {
    while (Serial1.available() > 0) {
      const int b = Serial1.read();
      if (b < 0) {
        break;
      }
      const uint8_t byte = static_cast<uint8_t>(b);
      if (!echoDone) {
        if (byte == pkt[echoMatched]) {
          echoBuf[echoMatched++] = byte;
          if (echoMatched == n) {
            echoDone = true;  // Full TX echo matched and discarded.
          }
          continue;
        }
        // Diverged before full TX echo: replay buffered prefix into parser.
        echoDone = true;
        if (echoMatched > 0) {
          parser.feed(echoBuf, echoMatched);
        }
      }
      parser.feed(&byte, 1);
      bus::Status st;
      if (parser.drain(&st, 1) > 0 && st.id == id && st.data_length >= 2) {
        if (st.has_error()) {
          lastServoError_ |= st.error;
        }
        consecutiveFailures_ = 0;
        *outSteps = bus::JoinWord(st.data, feetech::kEndianness) &
                    static_cast<uint16_t>(feetech::reg::kStepsPerRev - 1);
        return true;
      }
    }
  }
  recordFailure();
  return false;
}

bool StsBus::readServoTelemetry(uint8_t id, StsTelemetry* out, uint32_t timeoutUs) {
  if (!ready_ || out == nullptr) {
    return false;
  }
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  uint8_t pkt[16];
  const size_t n = bus::BuildRead(pkt, sizeof(pkt), id, feetech::reg::sram::kPresentPosL, 10);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure();
    return false;
  }
  uint8_t echoBuf[16];
  size_t echoMatched = 0;
  bool echoDone = (dirPin_ >= 0);
  bus::StatusParser parser;
  const uint32_t start = micros();
  while (micros() - start < timeoutUs) {
    while (Serial1.available() > 0) {
      const int b = Serial1.read();
      if (b < 0) break;
      const uint8_t byte = static_cast<uint8_t>(b);
      if (!echoDone) {
        if (byte == pkt[echoMatched]) {
          echoBuf[echoMatched++] = byte;
          if (echoMatched == n) echoDone = true;
          continue;
        }
        echoDone = true;
        if (echoMatched > 0) parser.feed(echoBuf, echoMatched);
      }
      parser.feed(&byte, 1);
      bus::Status st;
      if (parser.drain(&st, 1) > 0 && st.id == id && st.data_length >= 10) {
        if (st.has_error()) lastServoError_ |= st.error;
        consecutiveFailures_ = 0;
        const uint8_t* d = st.data;
        out->position_steps = bus::JoinWord(&d[0], feetech::kEndianness) &
                              static_cast<uint16_t>(feetech::reg::kStepsPerRev - 1);
        out->speed_raw = static_cast<int16_t>(bus::JoinWord(&d[2], feetech::kEndianness));
        out->load_raw = static_cast<int16_t>(bus::JoinWord(&d[4], feetech::kEndianness));
        out->voltage_dv = d[6];
        out->temperature_c = d[7];
        out->status = d[9];
        return true;
      }
    }
  }
  recordFailure();
  return false;
}

bool StsBus::ping(uint8_t id, uint32_t timeoutUs) {
  if (!ready_) {
    return false;
  }
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  uint8_t pkt[16];
  const size_t n = bus::BuildPing(pkt, sizeof(pkt), id);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure();
    return false;
  }
  uint8_t echoBuf[16];
  size_t echoMatched = 0;
  bool echoDone = (dirPin_ >= 0);
  bus::StatusParser parser;
  const uint32_t start = micros();
  while (micros() - start < timeoutUs) {
    while (Serial1.available() > 0) {
      const int b = Serial1.read();
      if (b < 0) {
        break;
      }
      const uint8_t byte = static_cast<uint8_t>(b);
      if (!echoDone) {
        if (byte == pkt[echoMatched]) {
          echoBuf[echoMatched++] = byte;
          if (echoMatched == n) {
            echoDone = true;
          }
          continue;
        }
        echoDone = true;
        if (echoMatched > 0) {
          parser.feed(echoBuf, echoMatched);
        }
      }
      parser.feed(&byte, 1);
      bus::Status st;
      if (parser.drain(&st, 1) > 0 && st.id == id) {
        if (st.has_error()) {
          lastServoError_ |= st.error;
        }
        consecutiveFailures_ = 0;
        return true;
      }
    }
  }
  recordFailure();
  return false;
}

StsBus& defaultStsBus() {
  static StsBus bus;
  return bus;
}

BusServoChannel::BusServoChannel(StsBus& bus, uint8_t id,
                                 int16_t rangeMinTenths, int16_t rangeMaxTenths,
                                 int8_t direction, int16_t offsetSteps)
    : bus_(bus),
      id_(id),
      rangeMinTenths_(rangeMinTenths),
      rangeMaxTenths_(rangeMaxTenths),
      direction_(direction),
      offsetSteps_(offsetSteps) {}

bool BusServoChannel::begin() {
  if (!bus_.isReady() || rangeMaxTenths_ <= rangeMinTenths_) {
    ready_ = false;
    return false;
  }
  ready_ = true;
  // Soft-start: cap startup slew rate and pre-load current position before enabling torque
  // so power-on never whips servos at full speed into mechanical stops.
  constexpr uint16_t kStartupSpeedStepsPerSec = 500;  // ~44 deg/s
  constexpr uint8_t kStartupAccel = 20;
  constexpr uint8_t kMaxBootAttempts = 3;
  bool profileOk = false;
  for (uint8_t attempt = 0; attempt < kMaxBootAttempts; ++attempt) {
    if (bus_.writeMotionProfile(id_, kStartupSpeedStepsPerSec, kStartupAccel)) {
      profileOk = true;
      break;
    }
    delay(5);
  }
  if (!profileOk) {
    ready_ = false;
    return false;
  }
  uint16_t presentSteps = 0;
  bool readOk = false;
  for (uint8_t attempt = 0; attempt < kMaxBootAttempts; ++attempt) {
    if (bus_.readPresentPos(id_, &presentSteps)) {
      readOk = true;
      break;
    }
    delay(5);
  }
  if (!readOk) {
    ready_ = false;
    return false;
  }
  lastReadTenths_ = feetech::CenteredStepsToTenths(presentSteps, rangeMinTenths_,
                                                   rangeMaxTenths_, direction_, offsetSteps_);
  if (!bus_.writeGoalPos(id_, presentSteps)) {
    ready_ = false;
    return false;
  }
  if (!bus_.writeTorqueEnable(id_, true)) {
    ready_ = false;
    return false;
  }
  return true;
}

void BusServoChannel::setTorqueEnable(bool enable) {
  if (enable && !ready_) {
    return;
  }
  if (!bus_.isReady()) {
    return;
  }
  bus_.writeTorqueEnable(id_, enable);
}

bool BusServoChannel::holdPresentPosition(uint32_t timeoutUs) {
  if (!ready_) {
    return false;
  }
  uint16_t presentSteps = 0;
  if (!bus_.readPresentPos(id_, &presentSteps, timeoutUs)) {
    return false;
  }
  return bus_.writeGoalPos(id_, presentSteps);
}

bool BusServoChannel::enableTorqueAtPresentPos(uint32_t timeoutUs) {
  if (!ready_) {
    return false;
  }
  if (!holdPresentPosition(timeoutUs)) {
    return false;
  }
  return bus_.writeTorqueEnable(id_, true);
}

uint16_t BusServoChannel::angleToSteps(int16_t tenths) const {
  return feetech::TenthsToCenteredSteps(tenths, rangeMinTenths_, rangeMaxTenths_,
                                        direction_, offsetSteps_);
}

uint16_t BusServoChannel::neutralSteps() const {
  const int16_t mid = static_cast<int16_t>(
      rangeMinTenths_ +
      (static_cast<int32_t>(rangeMaxTenths_) - rangeMinTenths_) / 2);
  return angleToSteps(mid);
}

bool BusServoChannel::setAngleTenths(int16_t tenths) {
  if (!ready_) {
    return false;
  }
  return bus_.writeGoalPos(id_, angleToSteps(tenths));
}

bool BusServoChannel::readAngleTenths(int16_t* outTenths, uint32_t timeoutUs) const {
  if (!ready_ || outTenths == nullptr) {
    return false;
  }
  uint16_t steps = 0;
  if (!bus_.readPresentPos(id_, &steps, timeoutUs)) {
    return false;
  }
  const int16_t tenths = feetech::CenteredStepsToTenthsUnwrapped(
      steps, lastReadTenths_, rangeMinTenths_, rangeMaxTenths_, direction_, offsetSteps_);
  lastReadTenths_ = tenths;
  *outTenths = tenths;
  return true;
}

void BusServoChannel::neutral() {
  if (!ready_) {
    return;
  }
  bus_.writeGoalPos(id_, neutralSteps());
}

}  // namespace hal
}  // namespace meister

#endif  // ARDUINO
