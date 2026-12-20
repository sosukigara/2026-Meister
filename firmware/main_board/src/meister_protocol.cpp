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

int16_t GetI16(const uint8_t* src) {
  return static_cast<int16_t>(static_cast<uint16_t>(src[0]) |
                              (static_cast<uint16_t>(src[1]) << 8));
}

size_t BuildFrame(uint8_t* buf, size_t cap, TypeId type,
                  const uint8_t* payload, size_t payloadSize) {
  const size_t frameSize = FrameSize(type);
  if (buf == nullptr || payload == nullptr ||
      cap < frameSize || payloadSize != PayloadSize(type)) {
    return 0;
  }
  size_t i = 0;
  buf[i++] = kHeaderByte;
  buf[i++] = static_cast<uint8_t>(type);
  for (size_t p = 0; p < payloadSize; ++p) {
    buf[i++] = payload[p];
  }
  buf[frameSize - 1] = ComputeChecksum(buf, frameSize - 1);
  return frameSize;
}

}  // namespace

uint8_t ComputeChecksum(const uint8_t* data, size_t len) {
  if (data == nullptr) {
    return 0;
  }
  uint8_t sum = 0;
  for (size_t i = 0; i < len; ++i) {
    sum ^= data[i];
  }
  return sum;
}

bool CheckChecksum(const uint8_t* frame, size_t frameSize) {
  if (frame == nullptr || frameSize == 0) {
    return false;
  }
  return ComputeChecksum(frame, frameSize) == 0;
}

size_t EncodeMotorVelocity(uint8_t* buf, size_t cap,
                           const int16_t (&vel)[kNumDriveMotors]) {
  uint8_t payload[kPayloadMotorVelocity];
  for (size_t i = 0; i < kNumDriveMotors; ++i) {
    PutI16(&payload[i * 2], vel[i]);
  }
  return BuildFrame(buf, cap, kCmdMotorVelocity, payload, sizeof(payload));
}

size_t EncodeSteeringAngle(uint8_t* buf, size_t cap,
                           const int16_t (&angle)[kNumSteeringServos]) {
  uint8_t payload[kPayloadSteeringAngle];
  for (size_t i = 0; i < kNumSteeringServos; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kCmdSteeringAngle, payload, sizeof(payload));
}

size_t EncodeArmAngle(uint8_t* buf, size_t cap,
                      const int16_t (&angle)[kNumArmServos]) {
  uint8_t payload[kPayloadArmAngle];
  for (size_t i = 0; i < kNumArmServos; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kCmdArmAngle, payload, sizeof(payload));
}

size_t EncodeGripper(uint8_t* buf, size_t cap, GripperCommand cmd) {
  const uint8_t payload[1] = {static_cast<uint8_t>(cmd)};
  return BuildFrame(buf, cap, kCmdGripper, payload, sizeof(payload));
}

size_t EncodeRockerAngle(uint8_t* buf, size_t cap,
                         const int16_t (&angle)[kNumRockerAxes]) {
  uint8_t payload[kPayloadRockerAngle];
  for (size_t i = 0; i < kNumRockerAxes; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kCmdRockerAngle, payload, sizeof(payload));
}

size_t EncodeEstop(uint8_t* buf, size_t cap, uint8_t reason) {
  const uint8_t payload[1] = {reason};
  return BuildFrame(buf, cap, kCmdEstop, payload, sizeof(payload));
}

size_t EncodeState(uint8_t* buf, size_t cap,
                   const int16_t (&encoder)[kNumDriveMotors],
                   uint8_t state, uint8_t errorFlags) {
  uint8_t payload[kPayloadState];
  for (size_t i = 0; i < kNumDriveMotors; ++i) {
    PutI16(&payload[i * 2], encoder[i]);
  }
  payload[kNumDriveMotors * 2]     = state;
  payload[kNumDriveMotors * 2 + 1] = errorFlags;
  return BuildFrame(buf, cap, kFbState, payload, sizeof(payload));
}

size_t EncodeError(uint8_t* buf, size_t cap, uint8_t errorCode) {
  const uint8_t payload[1] = {errorCode};
  return BuildFrame(buf, cap, kFbError, payload, sizeof(payload));
}

size_t EncodeImu(uint8_t* buf, size_t cap, int16_t yawTenths, uint8_t calib) {
  uint8_t payload[kPayloadImu];
  PutI16(&payload[0], yawTenths);
  payload[2] = calib;
  return BuildFrame(buf, cap, kFbImu, payload, sizeof(payload));
}

size_t EncodeArmFeedback(uint8_t* buf, size_t cap,
                         const int16_t (&angle)[kNumArmServos]) {
  uint8_t payload[kPayloadArmFeedback];
  for (size_t i = 0; i < kNumArmServos; ++i) {
    PutI16(&payload[i * 2], angle[i]);
  }
  return BuildFrame(buf, cap, kFbArmAngle, payload, sizeof(payload));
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
  const TypeId type = static_cast<TypeId>(data[1]);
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
  out->payloadSize = payloadSize;
  out->frameSize = frameSize;
  memcpy(out->payload, &data[2], payloadSize);
  return ParseResult::kOk;
}

int16_t FrameGetInt16(const Frame& frame, size_t offset) {
  if (offset > frame.payloadSize || frame.payloadSize - offset < sizeof(int16_t)) {
    return 0;
  }
  return GetI16(&frame.payload[offset]);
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
  // Scan buffered bytes after index 0 for the next header byte so embedded frames are not lost.
  size_t nextHeader = len_;
  for (size_t i = 1; i < len_; ++i) {
    if (buf_[i] == kHeaderByte) {
      nextHeader = i;
      break;
    }
  }
  if (nextHeader < len_) {
    const size_t remaining = len_ - nextHeader;
    memmove(buf_, buf_ + nextHeader, remaining);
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

  if (len_ < kMaxFrameSize) {
    buf_[len_++] = byte;
  } else {
    incrementError();
    resyncAfterError();
    if (len_ < kMaxFrameSize) {
      buf_[len_++] = byte;
    }
  }

  while (len_ >= 2) {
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
