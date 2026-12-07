#ifndef FOC_GUARD_H
#define FOC_GUARD_H

// Hardware timer watchdog: drops shared ENABLE via direct GPIO register write if
// the main loop stops feeding it while armed.
#include <Arduino.h>

class FocGuard {
 public:
  explicit FocGuard(int enable_pin);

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

#endif  // FOC_GUARD_H
