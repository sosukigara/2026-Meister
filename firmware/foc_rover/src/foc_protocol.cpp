#include "foc_protocol.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace foc {
namespace {

bool isBlank(char c) {
  return std::isspace(static_cast<unsigned char>(c)) != 0;
}

const char* skipBlank(const char* p) {
  while (*p != '\0' && isBlank(*p)) ++p;
  return p;
}

Command verbOf(char c) {
  switch (c) {
    case 'C': return Command::kCalibrate;
    case 'L': return Command::kSetCurrentLimit;
    case 'Z': return Command::kSetAlignVoltage;
    case 'T': return Command::kTorque;
    case 'W': return Command::kVelocity;
    case 'A': return Command::kAngle;
    case 'O': return Command::kOpenLoop;
    case 'D': return Command::kDiagnose;
    case 'I': return Command::kProbeCurrent;
    case 'P': return Command::kSetPolePairs;
    case 'V': return Command::kSetOpenLoopVoltage;
    case 'M': return Command::kSelectChannel;
    case 'S':
    case 's': return Command::kStop;
    case 'R': return Command::kRole;
    case '?': return Command::kHelp;
    default: return Command::kError;
  }
}

bool takesArgument(Command c) {
  return c == Command::kSetCurrentLimit || c == Command::kSetAlignVoltage ||
         c == Command::kTorque || c == Command::kVelocity || c == Command::kAngle ||
         c == Command::kOpenLoop ||
         c == Command::kSetPolePairs || c == Command::kSetOpenLoopVoltage ||
         c == Command::kSelectChannel;
}

}  // namespace

Request classify(const char* line) {
  Request req;
  if (line == nullptr) return req;

  const char* p = skipBlank(line);
  if (*p == '\0') {
    req.cmd = Command::kNone;
    return req;
  }

  const Command verb = verbOf(*p);
  if (verb == Command::kError) return req;
  req.cmd = verb;
  req.has_arg = takesArgument(verb);

  const char* argp = skipBlank(p + 1);
  if (!takesArgument(verb)) {
    req.cmd = (*argp == '\0') ? verb : Command::kError;
    return req;
  }

  char* end = nullptr;
  const float value = std::strtof(argp, &end);
  if (end == argp) {
    req.cmd = Command::kError;
    req.has_arg = false;
    return req;
  }
  const char* tail = skipBlank(end);
  if (*tail != '\0' || !std::isfinite(value)) {
    req.cmd = Command::kError;
    req.has_arg = false;
    return req;
  }

  req.arg = value;
  return req;
}

namespace {
inline void appendChar(char* out, size_t cap, size_t& pos, char c) {
  if (out != nullptr && cap > 0 && pos + 1 < cap) {
    out[pos] = c;
  }
  ++pos;
}

inline void appendUint(char* out, size_t cap, size_t& pos, uint32_t v) {
  char tmp[12];
  size_t n = 0;
  do {
    tmp[n++] = static_cast<char>('0' + (v % 10u));
    v /= 10u;
  } while (v != 0u);
  while (n > 0) {
    appendChar(out, cap, pos, tmp[--n]);
  }
}

inline void appendUint64(char* out, size_t cap, size_t& pos, uint64_t v) {
  char tmp[20];
  int n = 0;
  do {
    tmp[n++] = static_cast<char>('0' + (v % 10u));
    v /= 10u;
  } while (v != 0u);
  while (n > 0) {
    appendChar(out, cap, pos, tmp[--n]);
  }
}

inline void appendFixed(char* out, size_t cap, size_t& pos, float val,
                        uint32_t scale, uint8_t decimals) {
  constexpr uint8_t kMaxDecimals = 8;
  if (scale == 0u || decimals > kMaxDecimals) return;
  if (!std::isfinite(val)) val = 0.0f;
  const bool neg = val < 0.0f;
  const double mag = static_cast<double>(neg ? -val : val);
  constexpr double kMaxScaled = 9.0e15;
  const double scaled_d = mag * static_cast<double>(scale) + 0.5;
  const uint64_t scaled = (scaled_d >= kMaxScaled)
                              ? static_cast<uint64_t>(kMaxScaled)
                              : static_cast<uint64_t>(scaled_d);
  if (neg && scaled != 0u) {
    appendChar(out, cap, pos, '-');
  }
  appendUint64(out, cap, pos, scaled / static_cast<uint64_t>(scale));
  appendChar(out, cap, pos, '.');
  uint32_t frac = static_cast<uint32_t>(scaled % static_cast<uint64_t>(scale));
  char fbuf[8];
  for (int i = static_cast<int>(decimals) - 1; i >= 0; --i) {
    fbuf[i] = static_cast<char>('0' + (frac % 10u));
    frac /= 10u;
  }
  for (uint8_t i = 0; i < decimals; ++i) {
    appendChar(out, cap, pos, fbuf[i]);
  }
}
}  // namespace

size_t formatCsvRow(char* out, size_t cap, float t_s, uint8_t ch, float mech_rad,
                    float vel_rps, float iq, uint8_t mode, float id, float vq, float vd) {
  size_t pos = 0;
  appendFixed(out, cap, pos, t_s, 1000u, 3);
  appendChar(out, cap, pos, ',');
  appendUint(out, cap, pos, ch);
  appendChar(out, cap, pos, ',');
  appendFixed(out, cap, pos, mech_rad, 10000u, 4);
  appendChar(out, cap, pos, ',');
  appendFixed(out, cap, pos, vel_rps, 10000u, 4);
  appendChar(out, cap, pos, ',');
  appendFixed(out, cap, pos, iq, 1000u, 3);
  appendChar(out, cap, pos, ',');
  appendUint(out, cap, pos, mode);
  appendChar(out, cap, pos, ',');
  appendFixed(out, cap, pos, id, 1000u, 3);
  appendChar(out, cap, pos, ',');
  appendFixed(out, cap, pos, vq, 1000u, 3);
  appendChar(out, cap, pos, ',');
  appendFixed(out, cap, pos, vd, 1000u, 3);
  if (out != nullptr && cap > 0) {
    out[pos < cap ? pos : (cap - 1)] = '\0';
  }
  return pos;
}

size_t csvFieldCount(const char* row, size_t len) {
  if (row == nullptr || len == 0) return 0;
  size_t fields = 1;
  for (size_t i = 0; i < len; ++i) {
    if (row[i] == ',') ++fields;
  }
  return fields;
}

}  // namespace foc
