#include "adjust_command.h"

#include <string.h>

namespace servo_adjust {
namespace {

const char* SkipSpaces(const char* p) {
  while (*p == ' ' || *p == '\t') {
    ++p;
  }
  return p;
}

bool IsDigit(char c) { return c >= '0' && c <= '9'; }

bool ParseInt32(const char* p, int32_t* out) {
  p = SkipSpaces(p);
  bool negative = false;
  if (*p == '+' || *p == '-') {
    negative = (*p == '-');
    ++p;
  }
  if (!IsDigit(*p)) {
    return false;
  }
  int64_t value = 0;
  while (IsDigit(*p)) {
    value = value * 10 + (*p - '0');
    if (value > 1000000000LL) {
      return false;
    }
    ++p;
  }
  p = SkipSpaces(p);
  if (*p != '\0') {
    return false;
  }
  *out = static_cast<int32_t>(negative ? -value : value);
  return true;
}

// Angle input: non-negative decimal degrees, rounded to tenths (e.g. "90" -> 900, "45.5" -> 455).
bool ParseAngleTenths(const char* p, int32_t* out) {
  p = SkipSpaces(p);
  if (*p == '-') {
    return false;
  }
  int64_t whole = 0;
  int whole_digits = 0;
  while (IsDigit(*p)) {
    whole = whole * 10 + (*p - '0');
    if (whole > 100000) {
      return false;
    }
    ++whole_digits;
    ++p;
  }
  int frac_two_digits = 0;
  int frac_digits = 0;
  if (*p == '.') {
    ++p;
    if (!IsDigit(*p)) {
      return false;
    }
    while (IsDigit(*p)) {
      if (frac_digits < 2) {
        frac_two_digits = frac_two_digits * 10 + (*p - '0');
        ++frac_digits;
      }
      ++p;
    }
  }
  if (whole_digits == 0 && frac_digits == 0) {
    return false;
  }
  p = SkipSpaces(p);
  if (*p != '\0') {
    return false;
  }
  int32_t frac_tenths = 0;
  if (frac_digits == 1) {
    frac_tenths = frac_two_digits;
  } else if (frac_digits == 2) {
    frac_tenths = (frac_two_digits + 5) / 10;
  }
  *out = static_cast<int32_t>(whole * 10 + frac_tenths);
  return true;
}

Command Invalid() { return Command{CommandType::kInvalid, 0}; }

bool NoRest(const char* rest) { return *SkipSpaces(rest) == '\0'; }

Command IntArgCommand(CommandType type, const char* rest) {
  int32_t value = 0;
  if (!ParseInt32(rest, &value)) {
    return Invalid();
  }
  return Command{type, value};
}

}  // namespace

Command ParseCommand(const char* line) {
  if (line == nullptr) {
    return Invalid();
  }
  const char* p = SkipSpaces(line);
  if (*p == '\0') {
    return Command{CommandType::kNone, 0};
  }

  char token[8];
  size_t len = 0;
  bool too_long = false;
  while (*p != '\0' && *p != ' ' && *p != '\t') {
    if (len < sizeof(token) - 1) {
      char c = *p;
      if (c >= 'A' && c <= 'Z') {
        c = static_cast<char>(c - 'A' + 'a');
      }
      token[len++] = c;
    } else {
      too_long = true;
    }
    ++p;
  }
  token[len] = '\0';
  if (too_long) {
    return Invalid();
  }
  const char* rest = p;

  if (token[0] == '?' && token[1] == '\0') {
    return NoRest(rest) ? Command{CommandType::kHelp, 0} : Invalid();
  }
  if (strcmp(token, "i") == 0) {
    return NoRest(rest) ? Command{CommandType::kInfo, 0} : Invalid();
  }
  if (strcmp(token, "c") == 0) {
    return NoRest(rest) ? Command{CommandType::kNeutral, 0} : Invalid();
  }
  if (strcmp(token, "s") == 0) {
    return NoRest(rest) ? Command{CommandType::kToggleSweep, 0} : Invalid();
  }
  if (strcmp(token, "o") == 0) {
    return NoRest(rest) ? Command{CommandType::kOutputOff, 0} : Invalid();
  }
  if (strcmp(token, "on") == 0) {
    return NoRest(rest) ? Command{CommandType::kOutputOn, 0} : Invalid();
  }
  if (strcmp(token, "mn") == 0) {
    return IntArgCommand(CommandType::kSetMin, rest);
  }
  if (strcmp(token, "mx") == 0) {
    return IntArgCommand(CommandType::kSetMax, rest);
  }
  if (strcmp(token, "nt") == 0) {
    return IntArgCommand(CommandType::kSetNeutral, rest);
  }
  if (strcmp(token, "st") == 0) {
    return IntArgCommand(CommandType::kSetStep, rest);
  }
  if (strcmp(token, "a") == 0) {
    int32_t tenths = 0;
    if (!ParseAngleTenths(rest, &tenths)) {
      return Invalid();
    }
    return Command{CommandType::kSetAngle, tenths};
  }

  if (token[0] == '+' || token[0] == '-') {
    int32_t steps = 1;
    if (token[1] != '\0') {
      if (!NoRest(rest) || !ParseInt32(token + 1, &steps) || steps < 0) {
        return Invalid();
      }
    } else if (!NoRest(rest)) {
      if (!ParseInt32(rest, &steps) || steps < 0) {
        return Invalid();
      }
    }
    return Command{token[0] == '+' ? CommandType::kJogUp : CommandType::kJogDown, steps};
  }

  if (IsDigit(token[0])) {
    if (!NoRest(rest)) {
      return Invalid();
    }
    int32_t pulse_us = 0;
    if (!ParseInt32(token, &pulse_us)) {
      return Invalid();
    }
    return Command{CommandType::kSetPulse, pulse_us};
  }

  return Invalid();
}

}  // namespace servo_adjust
