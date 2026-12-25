#pragma once

#include <stdint.h>

#include "adjust_command.h"
#include "hal/push_button.h"
#include "hal/servo_output.h"
#include "serial_console.h"
#include "servo_adjust_state.h"

namespace servo_adjust {

class AdjustApp {
 public:
  AdjustApp();
  void Begin();
  void Poll();

 private:
  void HandleCommand(const Command& cmd);
  void SyncOutput(uint32_t now_ms, bool force_report);
  void PrintStatus() const;
  void PrintHelp() const;

  ServoAdjustState state_;
  ServoOutput servo_;
  PushButton button_;
  SerialConsole console_;

  bool output_enabled_ = true;
  uint16_t written_pulse_ = 0;
  bool off_written_ = true;

  uint16_t reported_pulse_ = 0;
  bool reported_enabled_ = false;
  bool reported_sweeping_ = false;
  bool reported_any_ = false;
  uint32_t last_report_ms_ = 0;
};

}  // namespace servo_adjust
