#pragma once

#include <stdint.h>

namespace servo_adjust {

enum class CommandType : uint8_t {
  kNone,
  kInvalid,
  kHelp,
  kInfo,
  kNeutral,
  kJogUp,
  kJogDown,
  kSetPulse,
  kSetAngle,
  kSetMin,
  kSetMax,
  kSetNeutral,
  kSetStep,
  kToggleSweep,
  kOutputOff,
  kOutputOn,
};

struct Command {
  CommandType type;
  // Units depend on type: pulse in us, angle in tenths of a degree, jog in steps.
  int32_t value;

  Command() : type(CommandType::kNone), value(0) {}
  Command(CommandType t, int32_t v) : type(t), value(v) {}
};

// Parses one serial line (without newline). Case-insensitive command words.
Command ParseCommand(const char* line);

}  // namespace servo_adjust
