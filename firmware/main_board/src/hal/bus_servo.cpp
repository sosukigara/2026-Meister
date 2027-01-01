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

void StsBus::recordFailure(uint8_t id) {
  if (consecutiveFailures_ < 0xFFFFu) {
    ++consecutiveFailures_;
  }
  if (id >= kTrackedIds) {
    return;
  }
  if (idFailures_[id] < 255) {
    ++idFailures_[id];
  }
  // Back off per ID after repeated timeouts so a missing servo does not stall every poll.
  if (idFailures_[id] >= 3) {
    const uint8_t shift = (idFailures_[id] - 3 > 4) ? 4 : (idFailures_[id] - 3);
    idBackoffUntilMs_[id] = millis() + (100u << shift);
  }
}

void StsBus::recordSuccess(uint8_t id) {
  consecutiveFailures_ = 0;
  if (id < kTrackedIds) {
    idFailures_[id] = 0;
    idBackoffUntilMs_[id] = 0;
  }
}

uint8_t StsBus::idFailures(uint8_t id) const {
  return (id < kTrackedIds) ? idFailures_[id] : 0;
}

bool StsBus::isIdBackedOff(uint8_t id) const {
  return id < kTrackedIds && idBackoffUntilMs_[id] != 0 &&
         static_cast<int32_t>(millis() - idBackoffUntilMs_[id]) < 0;
}

void StsBus::clearBusError() {
  lastServoError_ = 0;
  consecutiveFailures_ = 0;
  idFailures_.fill(0);
  idBackoffUntilMs_.fill(0);
}

bool StsBus::writeTorqueEnable(uint8_t id, bool enable) {
  uint8_t pkt[16];
  const uint8_t val = enable ? feetech::reg::kTorqueOn : feetech::reg::kTorqueOff;
  const size_t n = bus::BuildWrite(pkt, sizeof(pkt), id,
                                   feetech::reg::eprom::kTorqueEnable, &val, 1,
                                   feetech::kEndianness);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure(id);
    return false;
  }
  return true;
}

bool StsBus::writeTorqueEnableBroadcast(bool enable) {
  uint8_t pkt[16];
  const uint8_t val = enable ? feetech::reg::kTorqueOn : feetech::reg::kTorqueOff;
  const size_t n = bus::BuildBroadcastWrite(
      pkt, sizeof(pkt), feetech::reg::eprom::kTorqueEnable, &val, 1, feetech::kEndianness);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure(0);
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
    recordFailure(id);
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
    recordFailure(id);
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
    recordFailure(0);
    return false;
  }
  return true;
}

bool StsBus::readPresentPos(uint8_t id, uint16_t* outSteps, uint32_t timeoutUs,
                            bool ignoreBackoff) {
  if (!ready_ || outSteps == nullptr || (!ignoreBackoff && isIdBackedOff(id))) {
    return false;
  }
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  uint8_t pkt[16];
  const size_t n = bus::BuildRead(pkt, sizeof(pkt), id,
                                  feetech::reg::sram::kPresentPosL, 2);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure(id);
    return false;
  }
  // Buffer candidate echo bytes; only discard if all n bytes match the TX packet exactly.
  // If divergence occurs mid-way (e.g. adapter suppresses echo so Status header arrives first),
  // replay the buffered bytes into StatusParser instead of swallowing the Status frame.
  uint8_t echoBuf[16];
  size_t echoMatched = 0;
  bool echoDone = false;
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
      if (parser.drain(&st, 1) > 0 && st.id == id && st.data_length == 2) {
        // A READ request itself is a checksum-valid frame with id+length=4, error=0x02
        // (READ instruction) and payload {addr, 2}; never accept that echo as a status.
        if (bus::IsReadRequestEcho(st, id, feetech::reg::sram::kPresentPosL, 2)) {
          continue;
        }
        if (st.has_error()) {
          lastServoError_ |= st.error;
        }
        recordSuccess(id);
        *outSteps = feetech::PresentPositionToSteps(
            bus::JoinWord(st.data, feetech::kEndianness));
        return true;
      }
    }
  }
  recordFailure(id);
  return false;
}

bool StsBus::readServoTelemetry(uint8_t id, StsTelemetry* out, uint32_t timeoutUs) {
  if (!ready_ || out == nullptr || isIdBackedOff(id)) {
    return false;
  }
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  uint8_t pkt[16];
  const size_t n = bus::BuildRead(pkt, sizeof(pkt), id, feetech::reg::sram::kPresentPosL, 10);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure(id);
    return false;
  }
  uint8_t echoBuf[16];
  size_t echoMatched = 0;
  bool echoDone = false;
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
      if (parser.drain(&st, 1) > 0 && st.id == id && st.data_length == 10) {
        if (st.has_error()) lastServoError_ |= st.error;
        recordSuccess(id);
        const uint8_t* d = st.data;
        out->position_steps = feetech::PresentPositionToSteps(
            bus::JoinWord(&d[0], feetech::kEndianness));
        out->speed_raw = static_cast<int16_t>(bus::JoinWord(&d[2], feetech::kEndianness));
        out->load_raw = static_cast<int16_t>(bus::JoinWord(&d[4], feetech::kEndianness));
        out->voltage_dv = d[6];
        out->temperature_c = d[7];
        out->status = d[9];
        return true;
      }
    }
  }
  recordFailure(id);
  return false;
}

bool StsBus::ping(uint8_t id, uint32_t timeoutUs) {
  if (!ready_ || isIdBackedOff(id)) {
    return false;
  }
  while (Serial1.available() > 0) {
    Serial1.read();
  }
  uint8_t pkt[16];
  const size_t n = bus::BuildPing(pkt, sizeof(pkt), id);
  if (n == 0 || !sendPacket(pkt, n)) {
    recordFailure(id);
    return false;
  }
  uint8_t echoBuf[16];
  size_t echoMatched = 0;
  bool echoDone = false;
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
      if (parser.drain(&st, 1) > 0 && st.id == id && st.data_length == 0 &&
          !bus::IsPingRequestEcho(st, id)) {
        if (st.has_error()) {
          lastServoError_ |= st.error;
        }
        recordSuccess(id);
        return true;
      }
    }
  }
  recordFailure(id);
  return false;
}

StsBus& defaultStsBus() {
  static StsBus bus;
  return bus;
}

BusServoChannel::BusServoChannel(StsBus& bus, uint8_t id,
                                 int16_t rangeMinTenths, int16_t rangeMaxTenths,
                                 int8_t direction, int16_t offsetSteps,
                                 BusMotionProfile operating_profile)
    : bus_(bus),
      id_(id),
      rangeMinTenths_(rangeMinTenths),
      rangeMaxTenths_(rangeMaxTenths),
      direction_(direction),
      offsetSteps_(offsetSteps),
      operating_profile_(operating_profile) {}

bool BusServoChannel::ensureReady() {
  if (ready_) {
    return true;
  }
  const uint32_t now = millis();
  if (next_retry_ms_ != 0 && static_cast<int32_t>(now - next_retry_ms_) < 0) {
    return false;
  }
  return begin();
}

bool BusServoChannel::begin() {
  ready_ = false;
  if (!bus_.isReady() || rangeMaxTenths_ <= rangeMinTenths_) {
    return false;
  }
  auto schedule_retry = [this]() {
    if (begin_failures_ < 255) {
      ++begin_failures_;
    }
    const uint8_t shift = (begin_failures_ - 1 > 4) ? 4 : (begin_failures_ - 1);
    next_retry_ms_ = millis() + (250u << shift);
  };
  constexpr uint8_t kMaxBootAttempts = 3;

  // 1) Soft-start: cap startup slew rate and pre-load current position before enabling torque
  // so power-on never whips servos at full speed into mechanical stops.
  bool profileOk = false;
  for (uint8_t attempt = 0; attempt < kMaxBootAttempts; ++attempt) {
    if (bus_.writeMotionProfile(id_, kBusStartupProfile.speed_steps_per_sec,
                                kBusStartupProfile.accel)) {
      profileOk = true;
      break;
    }
    delay(5);
  }
  if (!profileOk) {
    schedule_retry();
    return false;
  }
  uint16_t presentSteps = 0;
  bool readOk = false;
  for (uint8_t attempt = 0; attempt < kMaxBootAttempts; ++attempt) {
    if (bus_.readPresentPos(id_, &presentSteps, 3000, true)) {
      readOk = true;
      break;
    }
    delay(5);
  }
  if (!readOk) {
    schedule_retry();
    return false;
  }
  lastReadTenths_ = feetech::CenteredStepsToTenths(presentSteps, rangeMinTenths_,
                                                   rangeMaxTenths_, direction_, offsetSteps_);
  if (!bus_.writeGoalPos(id_, presentSteps)) {
    schedule_retry();
    return false;
  }
  if (!bus_.writeTorqueEnable(id_, true)) {
    schedule_retry();
    return false;
  }
  // 2) Soft-start complete: apply the axis-specific operating speed/acceleration.
  bool operatingOk = false;
  for (uint8_t attempt = 0; attempt < kMaxBootAttempts; ++attempt) {
    if (bus_.writeMotionProfile(id_, operating_profile_.speed_steps_per_sec,
                                operating_profile_.accel)) {
      operatingOk = true;
      break;
    }
    delay(5);
  }
  if (!operatingOk) {
    schedule_retry();
    return false;
  }
  ready_ = true;
  begin_failures_ = 0;
  next_retry_ms_ = 0;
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
  if (!bus_.readPresentPos(id_, &presentSteps, timeoutUs, true)) {
    return false;
  }
  return bus_.writeGoalPos(id_, presentSteps);
}

bool BusServoChannel::enableTorqueAtPresentPos(uint32_t timeoutUs) {
  if (!ready_ && !begin()) {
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

bool BusServoChannel::readTelemetryAndAngleTenths(StsTelemetry* outTelemetry,
                                                  int16_t* outTenths,
                                                  uint32_t timeoutUs) const {
  if (!ready_ || outTelemetry == nullptr || outTenths == nullptr) {
    return false;
  }
  if (!bus_.readServoTelemetry(id_, outTelemetry, timeoutUs)) {
    return false;
  }
  const int16_t tenths = feetech::CenteredStepsToTenthsUnwrapped(
      outTelemetry->position_steps, lastReadTenths_, rangeMinTenths_, rangeMaxTenths_,
      direction_, offsetSteps_);
  lastReadTenths_ = tenths;
  *outTenths = tenths;
  return true;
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
