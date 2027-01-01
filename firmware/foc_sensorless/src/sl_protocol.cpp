#include "sl_protocol.h"

#include <cstring>

namespace sl_proto {
namespace {

void PutI16(uint8_t* d, int16_t v) {
  const uint16_t u = static_cast<uint16_t>(v);
  d[0] = static_cast<uint8_t>(u & 0xFF);
  d[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
}

void PutU16(uint8_t* d, uint16_t u) {
  d[0] = static_cast<uint8_t>(u & 0xFF);
  d[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
}

void PutU32(uint8_t* d, uint32_t u) {
  d[0] = static_cast<uint8_t>(u & 0xFF);
  d[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
  d[2] = static_cast<uint8_t>((u >> 16) & 0xFF);
  d[3] = static_cast<uint8_t>((u >> 24) & 0xFF);
}

void PutI32(uint8_t* d, int32_t v) { PutU32(d, static_cast<uint32_t>(v)); }

int16_t GetI16(const uint8_t* d) {
  return static_cast<int16_t>(static_cast<uint16_t>(d[0]) |
                              (static_cast<uint16_t>(d[1]) << 8));
}

uint16_t GetU16(const uint8_t* d) {
  return static_cast<uint16_t>(d[0]) | (static_cast<uint16_t>(d[1]) << 8);
}

uint32_t GetU32(const uint8_t* d) {
  return static_cast<uint32_t>(d[0]) |
         (static_cast<uint32_t>(d[1]) << 8) |
         (static_cast<uint32_t>(d[2]) << 16) |
         (static_cast<uint32_t>(d[3]) << 24);
}

int32_t GetI32(const uint8_t* d) { return static_cast<int32_t>(GetU32(d)); }

size_t BuildFrame(uint8_t* buf, size_t cap, TypeId type, uint8_t seq,
                  const uint8_t* payload, size_t payloadSize) {
  const size_t frameSize = FrameSize(type);
  if (buf == nullptr || payload == nullptr || cap < frameSize ||
      payloadSize != PayloadSize(type)) {
    return 0;
  }
  buf[0] = kHeader0;
  buf[1] = kHeader1;
  buf[2] = static_cast<uint8_t>(type);
  buf[3] = seq;
  for (size_t i = 0; i < payloadSize; ++i) {
    buf[4 + i] = payload[i];
  }
  buf[frameSize - 1] = Crc8Maxim(&buf[2], frameSize - 3);
  return frameSize;
}

}  // namespace

uint8_t Crc8Maxim(const uint8_t* data, size_t len) {
  if (data == nullptr) return 0;
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x01u) ? static_cast<uint8_t>((crc >> 1) ^ 0x8Cu)
                          : static_cast<uint8_t>(crc >> 1);
    }
  }
  return crc;
}

bool CheckChecksum(const uint8_t* frame, size_t frameSize) {
  if (frame == nullptr || frameSize < 5) return false;
  return Crc8Maxim(&frame[2], frameSize - 3) == frame[frameSize - 1];
}

size_t EncodeDualVel(uint8_t* buf, size_t cap, uint8_t seq, const DualVelCommand& cmd) {
  uint8_t p[kPayloadDualVel];
  PutI16(&p[0], cmd.m0_rps_x100);
  PutI16(&p[2], cmd.m1_rps_x100);
  p[4] = cmd.flags;
  return BuildFrame(buf, cap, kCmdDualVel, seq, p, sizeof(p));
}

size_t EncodeConfig(uint8_t* buf, size_t cap, uint8_t seq, const ConfigCommand& cmd) {
  uint8_t p[kPayloadConfig];
  PutU16(&p[0], cmd.phase_lim_ma);
  PutU16(&p[2], cmd.bus_lim_ma);
  p[4] = cmd.power_profile;
  p[5] = cmd.mode_req;
  return BuildFrame(buf, cap, kCmdConfig, seq, p, sizeof(p));
}

size_t EncodeEstop(uint8_t* buf, size_t cap, uint8_t seq, bool engage, uint8_t reason) {
  uint8_t p[kPayloadEstop];
  p[0] = engage ? 1 : 0;
  p[1] = reason;
  return BuildFrame(buf, cap, kCmdEstop, seq, p, sizeof(p));
}

size_t EncodeCalib(uint8_t* buf, size_t cap, uint8_t seq, CalibOp op, uint8_t ch_mask) {
  uint8_t p[kPayloadCalib];
  p[0] = static_cast<uint8_t>(op);
  p[1] = ch_mask;
  return BuildFrame(buf, cap, kCmdCalib, seq, p, sizeof(p));
}

size_t EncodeDualState(uint8_t* buf, size_t cap, uint8_t seq, const DualStateFeedback& fb) {
  uint8_t p[kPayloadDualState];
  const DualStateM0 chs[2] = {fb.m0, fb.m1};
  size_t off = 0;
  for (int c = 0; c < 2; ++c) {
    PutI32(&p[off], chs[c].wheel_mrad);
    PutI16(&p[off + 4], chs[c].vel_rps_x100);
    PutI16(&p[off + 6], chs[c].iq_ma);
    PutI16(&p[off + 8], chs[c].id_ma);
    p[off + 10] = chs[c].st_flags;
    off += 11;
  }
  PutU16(&p[off], fb.vin_mv);
  PutU16(&p[off + 2], fb.ibus_ma);
  p[off + 4] = fb.thermal_pct;
  p[off + 5] = fb.fault_code;
  p[off + 6] = fb.rx_crc_err;
  return BuildFrame(buf, cap, kFbDualState, seq, p, sizeof(p));
}

size_t EncodeFaultEvent(uint8_t* buf, size_t cap, uint8_t seq, const FaultEvent& ev) {
  uint8_t p[kPayloadFault];
  p[0] = ev.ch;
  p[1] = ev.fault_code;
  PutU16(&p[2], ev.peak_ma);
  PutU16(&p[4], ev.vin_mv);
  PutU32(&p[6], ev.uptime_ms);
  return BuildFrame(buf, cap, kFbFaultEvent, seq, p, sizeof(p));
}

size_t EncodeCalibAck(uint8_t* buf, size_t cap, uint8_t seq, const CalibAck& ack) {
  uint8_t p[kPayloadCalibAck];
  p[0] = ack.op;
  p[1] = ack.ch;
  p[2] = ack.status;
  PutI32(&p[3], ack.val0_x1000);
  PutI32(&p[7], ack.val1_x1000);
  return BuildFrame(buf, cap, kFbCalibAck, seq, p, sizeof(p));
}

size_t EncodeDebugState(uint8_t* buf, size_t cap, uint8_t seq, const DebugStateFeedback& fb) {
  if (buf == nullptr || cap < FrameSize(kFbDebug)) return 0;
  uint8_t p[kPayloadDebug];
  size_t off = 0;
  for (int c = 0; c < 2; ++c) {
    const DebugChannel& d = fb.ch[c];
    PutI16(&p[off + 0], d.vel_cmd_rps_x100);
    PutI16(&p[off + 2], d.vel_obs_rps_x100);
    PutI16(&p[off + 4], d.vq_mv);
    PutI16(&p[off + 6], d.vd_mv);
    PutI16(&p[off + 8], d.iq_cmd_ma);
    PutI16(&p[off + 10], d.id_cmd_ma);
    PutI16(&p[off + 12], d.iq_ma);
    PutI16(&p[off + 14], d.id_ma);
    PutU16(&p[off + 16], d.ilim_ma);
    PutU16(&p[off + 18], d.peak_ma);
    PutI16(&p[off + 20], d.integrator_ma);
    PutI16(&p[off + 22], d.outer_trim_rps_x100);
    PutI16(&p[off + 24], d.phase_err_cdeg);
    PutU16(&p[off + 26], d.as5600_raw);
    PutU16(&p[off + 28], d.flux_permille);
    PutI16(&p[off + 30], d.disturb_d_mv);
    PutU16(&p[off + 32], d.theta_flux_cdeg);
    p[off + 34] = d.state;
    p[off + 35] = d.flags;
    p[off + 36] = d.resync_count;
    p[off + 37] = d.fault_reason;
    off += 38;
  }
  PutU32(&p[76], fb.uptime_ms);
  PutU16(&p[80], fb.loop_foc_hz_x10);
  PutU16(&p[82], fb.rx_crc_err);
  PutU16(&p[84], fb.tx_drop);
  p[86] = fb.guard_tripped;
  p[87] = fb.fault_code;
  for (size_t i = 0; i < 6; ++i) PutU16(&p[88 + 2 * i], fb.as5600_stats[i]);
  return BuildFrame(buf, cap, kFbDebug, seq, p, sizeof(p));
}

bool DecodeDualVel(const Frame& f, DualVelCommand* out) {
  if (out == nullptr || f.type != kCmdDualVel || f.payloadSize != kPayloadDualVel) return false;
  out->m0_rps_x100 = GetI16(&f.payload[0]);
  out->m1_rps_x100 = GetI16(&f.payload[2]);
  out->flags = f.payload[4];
  return true;
}

bool DecodeConfig(const Frame& f, ConfigCommand* out) {
  if (out == nullptr || f.type != kCmdConfig || f.payloadSize != kPayloadConfig) return false;
  out->phase_lim_ma = GetU16(&f.payload[0]);
  out->bus_lim_ma = GetU16(&f.payload[2]);
  out->power_profile = f.payload[4];
  out->mode_req = f.payload[5];
  return true;
}

bool DecodeEstop(const Frame& f, bool* engage, uint8_t* reason) {
  if (engage == nullptr || reason == nullptr || f.type != kCmdEstop ||
      f.payloadSize != kPayloadEstop) {
    return false;
  }
  *engage = (f.payload[0] != 0);
  *reason = f.payload[1];
  return true;
}

bool DecodeCalib(const Frame& f, CalibOp* op, uint8_t* ch_mask) {
  if (op == nullptr || ch_mask == nullptr || f.type != kCmdCalib ||
      f.payloadSize != kPayloadCalib) {
    return false;
  }
  *op = static_cast<CalibOp>(f.payload[0]);
  *ch_mask = f.payload[1];
  return true;
}

bool DecodeDualState(const Frame& f, DualStateFeedback* out) {
  if (out == nullptr || f.type != kFbDualState || f.payloadSize != kPayloadDualState) return false;
  DualStateM0* chs[2] = {&out->m0, &out->m1};
  size_t off = 0;
  for (int c = 0; c < 2; ++c) {
    chs[c]->wheel_mrad = GetI32(&f.payload[off]);
    chs[c]->vel_rps_x100 = GetI16(&f.payload[off + 4]);
    chs[c]->iq_ma = GetI16(&f.payload[off + 6]);
    chs[c]->id_ma = GetI16(&f.payload[off + 8]);
    chs[c]->st_flags = f.payload[off + 10];
    off += 11;
  }
  out->vin_mv = GetU16(&f.payload[off]);
  out->ibus_ma = GetU16(&f.payload[off + 2]);
  out->thermal_pct = f.payload[off + 4];
  out->fault_code = f.payload[off + 5];
  out->rx_crc_err = f.payload[off + 6];
  return true;
}

bool DecodeFaultEvent(const Frame& f, FaultEvent* out) {
  if (out == nullptr || f.type != kFbFaultEvent || f.payloadSize != kPayloadFault) return false;
  out->ch = f.payload[0];
  out->fault_code = f.payload[1];
  out->peak_ma = GetU16(&f.payload[2]);
  out->vin_mv = GetU16(&f.payload[4]);
  out->uptime_ms = GetU32(&f.payload[6]);
  return true;
}

bool DecodeCalibAck(const Frame& f, CalibAck* out) {
  if (out == nullptr || f.type != kFbCalibAck || f.payloadSize != kPayloadCalibAck) return false;
  out->op = f.payload[0];
  out->ch = f.payload[1];
  out->status = f.payload[2];
  out->val0_x1000 = GetI32(&f.payload[3]);
  out->val1_x1000 = GetI32(&f.payload[7]);
  return true;
}

bool DecodeDebugState(const Frame& f, DebugStateFeedback* out) {
  if (out == nullptr || f.type != kFbDebug || f.payloadSize != kPayloadDebug) return false;
  size_t off = 0;
  for (int c = 0; c < 2; ++c) {
    DebugChannel& d = out->ch[c];
    d.vel_cmd_rps_x100 = GetI16(&f.payload[off + 0]);
    d.vel_obs_rps_x100 = GetI16(&f.payload[off + 2]);
    d.vq_mv = GetI16(&f.payload[off + 4]);
    d.vd_mv = GetI16(&f.payload[off + 6]);
    d.iq_cmd_ma = GetI16(&f.payload[off + 8]);
    d.id_cmd_ma = GetI16(&f.payload[off + 10]);
    d.iq_ma = GetI16(&f.payload[off + 12]);
    d.id_ma = GetI16(&f.payload[off + 14]);
    d.ilim_ma = GetU16(&f.payload[off + 16]);
    d.peak_ma = GetU16(&f.payload[off + 18]);
    d.integrator_ma = GetI16(&f.payload[off + 20]);
    d.outer_trim_rps_x100 = GetI16(&f.payload[off + 22]);
    d.phase_err_cdeg = GetI16(&f.payload[off + 24]);
    d.as5600_raw = GetU16(&f.payload[off + 26]);
    d.flux_permille = GetU16(&f.payload[off + 28]);
    d.disturb_d_mv = GetI16(&f.payload[off + 30]);
    d.theta_flux_cdeg = GetU16(&f.payload[off + 32]);
    d.state = f.payload[off + 34];
    d.flags = f.payload[off + 35];
    d.resync_count = f.payload[off + 36];
    d.fault_reason = f.payload[off + 37];
    off += 38;
  }
  out->uptime_ms = GetU32(&f.payload[76]);
  out->loop_foc_hz_x10 = GetU16(&f.payload[80]);
  out->rx_crc_err = GetU16(&f.payload[82]);
  out->tx_drop = GetU16(&f.payload[84]);
  out->guard_tripped = f.payload[86];
  out->fault_code = f.payload[87];
  for (size_t i = 0; i < 6; ++i) out->as5600_stats[i] = GetU16(&f.payload[88 + 2 * i]);
  return true;
}

bool ParseFrame(const uint8_t* data, size_t len, Frame* out) {
  if (out == nullptr || data == nullptr) return false;
  if (len < 2) return false;
  if (data[0] != kHeader0) return false;
  if (len < 3) return false;
  if (data[1] != kHeader1) return false;
  const TypeId type = static_cast<TypeId>(data[2]);
  const size_t ps = PayloadSize(type);
  if (ps == 0) return false;
  const size_t fs = FrameSize(type);
  if (len < fs) return false;
  if (!CheckChecksum(data, fs)) return false;
  out->type = type;
  out->seq = data[3];
  out->payloadSize = ps;
  out->frameSize = fs;
  std::memcpy(out->payload, &data[4], ps);
  return true;
}

int16_t FrameGetI16(const Frame& f, size_t off) {
  return (off + 2 <= f.payloadSize) ? GetI16(&f.payload[off]) : 0;
}
uint16_t FrameGetU16(const Frame& f, size_t off) {
  return (off + 2 <= f.payloadSize) ? GetU16(&f.payload[off]) : 0;
}
uint32_t FrameGetU32(const Frame& f, size_t off) {
  return (off + 4 <= f.payloadSize) ? GetU32(&f.payload[off]) : 0;
}
uint8_t FrameGetU8(const Frame& f, size_t off) {
  return (off < f.payloadSize) ? f.payload[off] : 0;
}

void StreamDecoder::reset() {
  len_ = 0;
  errorCount_ = 0;
}

void StreamDecoder::incrementError() {
  if (errorCount_ < UINT32_MAX) ++errorCount_;
}

void StreamDecoder::resync() {
  size_t next = len_;
  for (size_t i = 1; i < len_; ++i) {
    if (buf_[i] == kHeader0) {
      if (i + 1 < len_) {
        if (buf_[i + 1] == kHeader1) {
          next = i;
          break;
        }
      } else {
        next = i;
        break;
      }
    }
  }
  if (next < len_) {
    const size_t rem = len_ - next;
    std::memmove(buf_, buf_ + next, rem);
    len_ = rem;
  } else {
    len_ = 0;
  }
}

bool StreamDecoder::feedByte(uint8_t byte, Frame* out) {
  if (len_ == 0) {
    if (byte != kHeader0) return false;
    buf_[len_++] = byte;
    return false;
  }
  if (len_ == 1 && buf_[0] == kHeader0 && byte != kHeader1) {
    if (byte == kHeader0) return false;
    len_ = 0;
    return false;
  }
  if (len_ < kMaxFrameSize) {
    buf_[len_++] = byte;
  } else {
    incrementError();
    resync();
    if (len_ < kMaxFrameSize) buf_[len_++] = byte;
  }
  while (len_ >= 3) {
    Frame tmp;
    if (ParseFrame(buf_, len_, &tmp)) {
      const size_t consumed = tmp.frameSize;
      if (consumed < len_) {
        std::memmove(buf_, buf_ + consumed, len_ - consumed);
        len_ -= consumed;
      } else {
        len_ = 0;
      }
      if (out != nullptr) *out = tmp;
      return true;
    }
    if (len_ < FrameSize(static_cast<TypeId>(buf_[2]))) {
      // TypeId may be unknown (PayloadSize 0) => FrameSize 5; keep collecting until past header.
      const size_t maybe = (PayloadSize(static_cast<TypeId>(buf_[2])) > 0)
                               ? FrameSize(static_cast<TypeId>(buf_[2]))
                               : 5;
      if (len_ < maybe) return false;
    }
    incrementError();
    resync();
  }
  return false;
}

}  // namespace sl_proto
