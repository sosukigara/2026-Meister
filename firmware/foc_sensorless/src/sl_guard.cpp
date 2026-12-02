#include "sl_guard.h"

#include <soc/gpio_struct.h>

#include "sl_config.h"

namespace {

SlGuard* g_guard = nullptr;

}  // namespace

SlGuard::SlGuard(int enable_pin) : pin_(enable_pin) {}

void IRAM_ATTR SlGuard::onTimer() {
  SlGuard* g = g_guard;
  if (g == nullptr || !g->armed_) return;
  const uint32_t next_ticks = g->ticks_ + 1u;
  g->ticks_ = next_ticks;
  if (next_ticks >= (sl_cfg::kGuardTimeoutMs / 10u)) {
    GPIO.out_w1tc = (1u << g->pin_);  // active-high ENABLE; direct register clear in ISR
    g->armed_ = false;
    g->tripped_ = true;
  }
}

void SlGuard::begin() {
  if (started_) return;
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW);
  g_guard = this;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  timer_ = timerBegin(1000000);  // 1 MHz (1 us/tick)
  timerAttachInterrupt(timer_, &SlGuard::onTimer);
  timerAlarm(timer_, 10000, true, 0);  // 10 ms periodic
#else
  timer_ = timerBegin(0, 80, true);
  timerAttachInterrupt(timer_, &SlGuard::onTimer, true);
  timerAlarmWrite(timer_, 10000, true);
  timerAlarmEnable(timer_);
#endif
  started_ = true;
}

void SlGuard::arm() {
  if (tripped_) return;
  if (!armed_) {
    ticks_ = 0;
    armed_ = true;
  }
}

void SlGuard::disarm() {
  armed_ = false;
  ticks_ = 0;
}

void SlGuard::feed() {
  if (!tripped_) ticks_ = 0;
}

void SlGuard::clearTrip() {
  tripped_ = false;
  ticks_ = 0;
}
