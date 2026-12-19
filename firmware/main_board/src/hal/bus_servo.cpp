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
  return sendPacket(pkt, n);
}

bool StsBus::writeGoalPos(uint8_t id, uint16_t steps) {
  uint8_t data[2];
  bus::SplitWord(steps, data, feetech::kEndianness);
  uint8_t pkt[16];
  // data[] is already in wire byte order from SplitWord; pass kLittle so BuildWrite does not swap a second time.
  const size_t n = bus::BuildWrite(pkt, sizeof(pkt), id,
                                   feetech::reg::eprom::kGoalPosL, data, 2,
                                   bus::Endianness::kLittle);
  return sendPacket(pkt, n);
}

bool StsBus::syncWriteGoalPos(const uint8_t* ids, const uint16_t* steps,
                              size_t count) {
  uint8_t pkt[feetech::kMaxPacketSize];
  const size_t n = bus::BuildSyncWrite(
      pkt, sizeof(pkt), feetech::reg::eprom::kGoalPosL, ids, steps, count);
  return sendPacket(pkt, n);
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
    return false;
  }
  size_t echoMatched = 0;
  bus::StatusParser parser;
  const uint32_t start = micros();
  while (micros() - start < timeoutUs) {
    while (Serial1.available() > 0) {
      const int b = Serial1.read();
      if (b < 0) {
        break;
      }
      const uint8_t byte = static_cast<uint8_t>(b);
      if (dirPin_ < 0 && echoMatched < n) {
        if (byte == pkt[echoMatched]) {
          ++echoMatched;
          continue;
        }
        echoMatched = n;
      }
      parser.feed(&byte, 1);
      bus::Status st;
      if (parser.drain(&st, 1) > 0 && st.id == id && st.data_length >= 2) {
        *outSteps = bus::JoinWord(st.data, feetech::kEndianness) &
                    static_cast<uint16_t>(feetech::reg::kStepsPerRev - 1);
        return true;
      }
    }
  }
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
  if (!sendPacket(pkt, n)) {
    return false;
  }
  // On 1-wire half-duplex TTL buses (dirPin_ < 0), every TX byte echoes into Serial1 RX.
  // Discard the exact n echoed bytes so the PING echo is not misparsed as a Status frame.
  size_t echoMatched = 0;
  bus::StatusParser parser;
  const uint32_t start = micros();
  while (micros() - start < timeoutUs) {
    while (Serial1.available() > 0) {
      const int b = Serial1.read();
      if (b < 0) {
        break;
      }
      const uint8_t byte = static_cast<uint8_t>(b);
      if (dirPin_ < 0 && echoMatched < n) {
        if (byte == pkt[echoMatched]) {
          ++echoMatched;
          continue;
        }
        // Echo did not match; stop discarding and feed this byte to the status parser.
        echoMatched = n;
      }
      parser.feed(&byte, 1);
      bus::Status st;
      if (parser.drain(&st, 1) > 0 && st.id == id) {
        return true;
      }
    }
  }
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
  bus_.writeTorqueEnable(id_, true);
  neutral();
  return true;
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
  *outTenths = feetech::CenteredStepsToTenths(steps, rangeMinTenths_, rangeMaxTenths_,
                                              direction_, offsetSteps_);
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
