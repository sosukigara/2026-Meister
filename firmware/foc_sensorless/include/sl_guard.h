#ifndef SL_GUARD_H
#define SL_GUARD_H

#include <Arduino.h>

// Hardware timer watchdog: drops shared GPIO12 ENABLE via direct register write if loop stalls.
class SlGuard {
 public:
  explicit SlGuard(int enable_pin);

  void begin();
  void arm();
  void disarm();
  void feed();
  bool tripped() const;
  void clearTrip();

 private:
  static void IRAM_ATTR onTimer();

  int pin_;
  volatile uint32_t ticks_ = 0;
  volatile bool armed_ = false;
  volatile bool tripped_ = false;
  bool started_ = false;
  hw_timer_t* timer_ = nullptr;
  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

#endif  // SL_GUARD_H
