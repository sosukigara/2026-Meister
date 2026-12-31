#include "meister_protocol.h"

#include <string.h>

namespace meister {
namespace proto {

namespace {

void PutI16(uint8_t* dst, int16_t v) {
  const uint16_t u = static_cast<uint16_t>(v);
  dst[0] = static_cast<uint8_t>(u & 0xFF);
  dst[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
}

void PutU16(uint8_t* dst, uint16_t u) {
  dst[0] = static_cast<uint8_t>(u & 0xFF);
  dst[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
}

void PutU32(uint8_t* dst, uint32_t u) {
  dst[0] = static_cast<uint8_t>(u & 0xFF);
  dst[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
  dst[2] = static_cast<uint8_t>((u >> 16) & 0xFF);
  dst[3] = static_cast<uint8_t>((u >> 24) & 0xFF);
}

int16_t GetI16(const uint8_t* src) {
  return static_cast<int16_t>(static_cast<uint16_t>(src[0]) |
                              (static_cast<uint16_t>(src[1]) << 8));
}

uint16_t GetU16(const uint8_t* src) {
  return static_cast<uint16_t>(src[0]) |
         static_cast<uint16_t>(static_cast<uint16_t>(src[1]) << 8);
}

uint32_t GetU32(const uint8_t* src) {
  return static_cast<uint32_t>(src[0]) |
         (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) |
         (static_cast<uint32_t>(src[3]) << 24);
}

constexpr uint8_t kCrc8Table[256] = {
  0x00,0x5E,0xBC,0xE2,0x61,0x3F,0xDD,0x83,0xC2,0x9C,0x7E,0x20,0xA3,0xFD,0x1F,0x41,
  0x9D,0xC3,0x21,0x7F,0xFC,0xA2,0x40,0x1E,0x5F,0x01,0xE3,0xBD,0x3E,0x60,0x82,0xDC,
  0x23,0x7D,0x9F,0xC1,0x42,0x1C,0xFE,0xA0,0xE1,0xBF,0x5D,0x03,0x80,0xDE,0x3C,0x62,
  0xBE,0xE0,0x02,0x5C,0xDF,0x81,0x63,0x3D,0x7C,0x22,0xC0,0x9E,0x1D,0x43,0xA1,0xFF,
  0x46,0x18,0xFA,0xA4,0x27,0x79,0x9B,0xC5,0x84,0xDA,0x38,0x66,0xE5,0xBB,0x59,0x07,
  0xDB,0x85,0x67,0x39,0xBA,0xE4,0x06,0x58,0x19,0x47,0xA5,0xFB,0x78,0x26,0xC4,0x9A,
  0x65,0x3B,0xD9,0x87,0x04,0x5A,0xB8,0xE6,0xA7,0xF9,0x1B,0x45,0xC6,0x98,0x7A,0x24,
  0xF8,0xA6,0x44,0x1A,0x99,0xC7,0x25,0x7B,0x3A,0x64,0x86,0xD8,0x5B,0x05,0xE7,0xB9,
  0x8C,0xD2,0x30,0x6E,0xED,0xB3,0x51,0x0F,0x4E,0x10,0xF2,0xAC,0x2F,0x71,0x93,0xCD,
  0x11,0x4F,0xAD,0xF3,0x70,0x2E,0xCC,0x92,0xD3,0x8D,0x6F,0x31,0xB2,0xEC,0x0E,0x50,
  0xAF,0xF1,0x13,0x4D,0xCE,0x90,0x72,0x2C,0x6D,0x33,0xD1,0x8F,0x0C,0x52,0xB0,0xEE,
  0x32,0x6C,0x8E,0xD0,0x53,0x0D,0xEF,0xB1,0xF0,0xAE,0x4C,0x12,0x91,0xCF,0x2D,0x73,
  0xCA,0x94,0x76,0x28,0xAB,0xF5,0x17,0x49,0x08,0x56,0xB4,0xEA,0x69,0x37,0xD5,0x8B,
  0x57,0x09,0xEB,0xB5,0x36,0x68,0x8A,0xD4,0x95,0xCB,0x29,0x77,0xF4,0xAA,0x48,0x16,
  0xE9,0xB7,0x55,0x0B,0x88,0xD6,0x34,0x6A,0x2B,0x75,0x97,0xC9,0x4A,0x14,0xF6,0xA8,
  0x74,0x2A,0xC8,0x96,0x15,0x4B,0xA9,0xF7,0xB6,0xE8,0x0A,0x54,0xD7,0x89,0x6B,0x35,
};

size_t BuildFrame(uint8_t* buf, size_t cap, TypeId type, uint8_t seq,
                  const uint8_t* payload, size_t payloadSize) {
  const size_t frameSize = FrameSize(type);
  if (buf == nullptr || payload == nullptr ||
      cap < frameSize || payloadSize != PayloadSize(type)) {
    return 0;
  }
  buf[0] = kHeaderByte;
  buf[1] = kHeaderByte2;
  buf[2] = static_cast<uint8_t>(type);
  buf[3] = seq;
  for (size_t p = 0; p < payloadSize; ++p) {
    buf[4 + p] = payload[p];
  }
  buf[frameSize - 1] = Crc8Maxim(&buf[2], frameSize - 3);
  return frameSize;
}

bool HeaderAt(const uint8_t* buf, size_t len) {
  return buf != nullptr && len >= 2 && buf[0] == kHeaderByte && buf[1] == kHeaderByte2;
}

}  // namespace

uint8_t Crc8Maxim(const uint8_t* data, size_t len) {
  if (data == nullptr) {
    return 0;
  }
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc = kCrc8Table[static_cast<uint8_t>(crc ^ data[i])];
  }
  return crc;
}

uint8_t ComputeChecksum(const uint8_t* data, size_t len) {
  return Crc8Maxim(data, len);
}

bool CheckChecksum(const uint8_t* frame, size_t frameSize) {
  if (frame == nullptr || frameSize < 5) {
    return false;
  }
  return Crc8Maxim(&frame[2], frameSize - 3) == frame[frameSize - 1];
}

size_t EncodeSteeringAngle(uint8_t* buf, size_t cap, uint8_t seq,
                           const int16_t (&angle)[kNumSteeringServos]) {
  uint8_t payload[kPayloadSteeringAngle];
  for (size_t i = 0; i < kNumSteeringServos; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kCmdSteeringAngle, seq, payload, sizeof(payload));
}

size_t EncodeArmAngle(uint8_t* buf, size_t cap, uint8_t seq,
                      const int16_t (&angle)[kNumArmServos]) {
  uint8_t payload[kPayloadArmAngle];
  for (size_t i = 0; i < kNumArmServos; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kCmdArmAngle, seq, payload, sizeof(payload));
}

size_t EncodeGripper(uint8_t* buf, size_t cap, uint8_t seq, GripperCommand cmd,
                     int16_t angleTenths) {
  uint8_t payload[kPayloadGripper];
  payload[0] = static_cast<uint8_t>(cmd);
  PutI16(&payload[1], angleTenths);
  return BuildFrame(buf, cap, kCmdGripper, seq, payload, sizeof(payload));
}

size_t EncodeRockerAngle(uint8_t* buf, size_t cap, uint8_t seq,
                         const int16_t (&angle)[kNumRockerAxes]) {
  uint8_t payload[kPayloadRockerAngle];
  for (size_t i = 0; i < kNumRockerAxes; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kCmdRockerAngle, seq, payload, sizeof(payload));
}

size_t EncodeEstop(uint8_t* buf, size_t cap, uint8_t seq, bool engage,
                   uint8_t sourceMask) {
  uint8_t payload[kPayloadEstop];
  payload[0] = engage ? 1 : 0;
  payload[1] = sourceMask;
  return BuildFrame(buf, cap, kCmdEstop, seq, payload, sizeof(payload));
}

size_t EncodeHeartbeat(uint8_t* buf, size_t cap, uint8_t seq, uint32_t uptimeMs,
                       uint8_t flags) {
  uint8_t payload[kPayloadHeartbeat];
  PutU32(&payload[0], uptimeMs);
  payload[4] = flags;
  return BuildFrame(buf, cap, kCmdHeartbeat, seq, payload, sizeof(payload));
}

size_t EncodeState(uint8_t* buf, size_t cap, uint8_t seq, uint8_t stateFlags,
                   uint8_t errorFlags, uint8_t estopReason, uint8_t lastRxSeq,
                   uint16_t rxCrcErr, uint16_t busErrCnt, uint32_t uptimeMs) {
  uint8_t payload[kPayloadState];
  payload[0] = stateFlags;
  payload[1] = errorFlags;
  payload[2] = estopReason;
  payload[3] = lastRxSeq;
  PutU16(&payload[4], rxCrcErr);
  PutU16(&payload[6], busErrCnt);
  PutU32(&payload[8], uptimeMs);
  return BuildFrame(buf, cap, kFbState, seq, payload, sizeof(payload));
}

size_t EncodeError(uint8_t* buf, size_t cap, uint8_t seq, uint8_t errorCode,
                   uint8_t detailId, int16_t detailVal) {
  uint8_t payload[kPayloadError];
  payload[0] = errorCode;
  payload[1] = detailId;
  PutI16(&payload[2], detailVal);
  return BuildFrame(buf, cap, kFbError, seq, payload, sizeof(payload));
}

size_t EncodeImu(uint8_t* buf, size_t cap, uint8_t seq, int16_t yawTenths, uint8_t calib,
                 int16_t rollTenths, int16_t pitchTenths) {
  uint8_t payload[kPayloadImu];
  PutI16(&payload[0], yawTenths);
  payload[2] = calib;
  PutI16(&payload[3], rollTenths);
  PutI16(&payload[5], pitchTenths);
  return BuildFrame(buf, cap, kFbImu, seq, payload, sizeof(payload));
}

size_t EncodeArmFeedback(uint8_t* buf, size_t cap, uint8_t seq,
                         const int16_t (&angle)[kNumArmServos]) {
  uint8_t payload[kPayloadArmFeedback];
  for (size_t i = 0; i < kNumArmServos; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kFbArmAngle, seq, payload, sizeof(payload));
}

size_t EncodeSteerFeedback(uint8_t* buf, size_t cap, uint8_t seq,
                           const int16_t (&angle)[kNumSteeringServos]) {
  uint8_t payload[kPayloadSteerFeedback];
  for (size_t i = 0; i < kNumSteeringServos; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kFbSteerAngle, seq, payload, sizeof(payload));
}

size_t EncodeServoHealth(uint8_t* buf, size_t cap, uint8_t seq, uint8_t servoId,
                         int16_t posTenths, int16_t loadPermille, uint8_t voltDv,
                         uint8_t tempC, uint8_t hwError) {
  uint8_t payload[kPayloadServoHealth];
  payload[0] = servoId;
  PutI16(&payload[1], posTenths);
  PutI16(&payload[3], loadPermille);
  payload[5] = voltDv;
  payload[6] = tempC;
  payload[7] = hwError;
  return BuildFrame(buf, cap, kFbServoHealth, seq, payload, sizeof(payload));
}

ParseResult ParseFrame(const uint8_t* data, size_t len, Frame* out) {
  if (out == nullptr) {
    return ParseResult::kUnknownType;
  }
  if (data == nullptr) {
    return ParseResult::kBadHeader;
  }
  if (len < 2) {
    return ParseResult::kNeedMore;
  }
  if (data[0] != kHeaderByte) {
    return ParseResult::kBadHeader;
  }
  if (len < 3) {
    return ParseResult::kNeedMore;
  }
  if (data[1] != kHeaderByte2) {
    return ParseResult::kBadHeader;
  }
  const TypeId type = static_cast<TypeId>(data[2]);
  const size_t payloadSize = PayloadSize(type);
  if (payloadSize == 0) {
    return ParseResult::kUnknownType;
  }
  const size_t frameSize = FrameSize(type);
  if (len < frameSize) {
    return ParseResult::kNeedMore;
  }
  if (!CheckChecksum(data, frameSize)) {
    return ParseResult::kBadChecksum;
  }
  out->type = type;
  out->seq = data[3];
  out->payloadSize = payloadSize;
  out->frameSize = frameSize;
  memcpy(out->payload, &data[4], payloadSize);
  return ParseResult::kOk;
}

int16_t FrameGetInt16(const Frame& frame, size_t offset) {
  if (offset > frame.payloadSize || frame.payloadSize - offset < sizeof(int16_t)) {
    return 0;
  }
  return GetI16(&frame.payload[offset]);
}

uint16_t FrameGetU16(const Frame& frame, size_t offset) {
  if (offset > frame.payloadSize || frame.payloadSize - offset < sizeof(uint16_t)) {
    return 0;
  }
  return GetU16(&frame.payload[offset]);
}

uint32_t FrameGetU32(const Frame& frame, size_t offset) {
  if (offset > frame.payloadSize || frame.payloadSize - offset < sizeof(uint32_t)) {
    return 0;
  }
  return GetU32(&frame.payload[offset]);
}

uint8_t FrameGetU8(const Frame& frame, size_t offset) {
  if (offset >= frame.payloadSize) {
    return 0;
  }
  return frame.payload[offset];
}

void StreamDecoder::reset() {
  len_ = 0;
  errorCount_ = 0;
}

void StreamDecoder::incrementError() {
  if (errorCount_ < UINT32_MAX) {
    ++errorCount_;
  }
}

void StreamDecoder::resyncAfterError() {
  // Scan for the next 0xA5 0x5A pair starting at index 1; keep a trailing lone header.
  size_t next = len_;
  for (size_t i = 1; i < len_; ++i) {
    if (buf_[i] == kHeaderByte) {
      if (i + 1 < len_) {
        if (buf_[i + 1] == kHeaderByte2) {
          next = i;
          break;
        }
      } else {
        next = i;  // lone header at end; wait for next byte
        break;
      }
    }
  }
  if (next < len_) {
    const size_t remaining = len_ - next;
    memmove(buf_, buf_ + next, remaining);
    len_ = remaining;
  } else {
    len_ = 0;
  }
}

bool StreamDecoder::feedByte(uint8_t byte, Frame* out) {
  if (len_ == 0) {
    if (byte != kHeaderByte) {
      return false;
    }
    buf_[len_++] = byte;
    return false;
  }
  if (len_ == 1 && buf_[0] == kHeaderByte && byte != kHeaderByte2) {
    if (byte == kHeaderByte) {
      return false;  // restart header on 0xA5 0xA5
    }
    len_ = 0;
    return false;
  }

  if (len_ < kMaxFrameSize) {
    buf_[len_++] = byte;
  } else {
    incrementError();
    resyncAfterError();
    if (len_ < kMaxFrameSize) {
      buf_[len_++] = byte;
    }
  }

  while (len_ >= 3) {
    if (!HeaderAt(buf_, len_)) {
      incrementError();
      resyncAfterError();
      continue;
    }
    Frame tmp;
    const ParseResult r = ParseFrame(buf_, len_, &tmp);
    if (r == ParseResult::kNeedMore) {
      return false;
    }
    if (r == ParseResult::kOk) {
      const size_t consumed = tmp.frameSize;
      if (consumed < len_) {
        memmove(buf_, buf_ + consumed, len_ - consumed);
        len_ -= consumed;
      } else {
        len_ = 0;
      }
      if (out != nullptr) {
        *out = tmp;
      }
      return true;
    }
    incrementError();
    resyncAfterError();
  }
  return false;
}

}  // namespace proto
}  // namespace meister
