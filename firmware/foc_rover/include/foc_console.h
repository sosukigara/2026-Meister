#ifndef FOC_CONSOLE_H
#define FOC_CONSOLE_H

#include <Arduino.h>

#include "foc_board.h"
#include "foc_drive.h"
#include "foc_guard.h"
#include "foc_protocol.h"

class FocConsole {
 public:
  FocConsole(FocDrive& drive0, FocDrive& drive1, FocBoard& board);

  void begin();
  void poll();

 private:
  static constexpr size_t kRxBufCap = 64;

  FocDrive& drive(uint8_t ch);
  void pollSerialRx();
  bool prepareMotion(uint8_t ch);
  void stopBoth(bool clear_fault);
  void dispatch(const foc::Request& req);
  void serviceTelemetry();
  void printRow(uint8_t ch, FocDrive& d, uint32_t now_ms);
  void printHelp();

  FocDrive& drive0_;
  FocDrive& drive1_;
  FocBoard& board_;
  uint8_t selected_ = 0;
  uint32_t next_telemetry_ms_ = 0;
  uint8_t next_telemetry_ch_ = 0;
  uint32_t next_iol_ms_ = 0;
  bool total_over_ = false;
  uint32_t total_over_since_ms_ = 0;
  char rx_buf_[kRxBufCap] = {};
  size_t rx_len_ = 0;
  bool rx_overflow_ = false;
  FocGuard guard_;
  bool fault_reported_ = false;
};

#endif  // FOC_CONSOLE_H
