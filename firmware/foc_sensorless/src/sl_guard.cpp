#include "sl_guard.h"

#include <soc/gpio_struct.h>

#include "sl_config.h"

namespace {

SlGuard* volatile g_guard = nullptr;

}  // namespace

SlGuard::SlGuard(int enable_pin) : pin_(enable_pin) {}

void IRAM_ATTR SlGuard::onTimer() {
  SlGuard* g = g_guard;
  if (g == nullptr) return;
  portENTER_CRITICAL_ISR(&g->mux_);
  if (g->armed_) {
    const uint32_t next_ticks = g->ticks_ + 1u;
    g->ticks_ = next_ticks;
    if (next_ticks >= (sl_cfg::kGuardTimeoutMs / 10u)) {
      if (g->pin_ >= 0 && g->pin_ < 32) {
        GPIO.out_w1tc = (1u << g->pin_);  // active-high ENABLE; direct register clear in ISR
      }
      g->armed_ = false;
      g->tripped_ = true;
    }
  }
  portEXIT_CRITICAL_ISR(&g->mux_);
}

void SlGuard::begin() {
  if (started_) return;
  if (pin_ >= 0 && pin_ < 32) {
    pinMode(pin_, OUTPUT);
    digitalWrite(pin_, LOW);
  }
  g_guard = this;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  timer_ = timerBegin(1000000);  // 1 MHz (1 us/tick)
  if (timer_ == nullptr) {
    Serial.println(F("#ERR SlGuard timerBegin failed"));
    return;
  }
  timerAttachInterrupt(timer_, &SlGuard::onTimer);
  timerAlarm(timer_, 10000, true, 0);  // 10 ms periodic
#else
  timer_ = timerBegin(0, 80, true);
  if (timer_ == nullptr) {
    Serial.println(F("#ERR SlGuard timerBegin failed"));
    return;
  }
  timerAttachInterrupt(timer_, &SlGuard::onTimer, true);
  timerAlarmWrite(timer_, 10000, true);
  timerAlarmEnable(timer_);
#endif
  started_ = true;
}

void SlGuard::arm() {
  portENTER_CRITICAL(&mux_);
  if (!tripped_ && !armed_) {
    ticks_ = 0;
    armed_ = true;
  }
  portEXIT_CRITICAL(&mux_);
}

void SlGuard::disarm() {
  portENTER_CRITICAL(&mux_);
  armed_ = false;
  ticks_ = 0;
  portEXIT_CRITICAL(&mux_);
}

void SlGuard::feed() {
  portENTER_CRITICAL(&mux_);
  if (!tripped_) ticks_ = 0;
  portEXIT_CRITICAL(&mux_);
}

bool SlGuard::tripped() const {
  portENTER_CRITICAL(&mux_);
  const bool t = tripped_;
  portEXIT_CRITICAL(&mux_);
  return t;
}

void SlGuard::clearTrip() {
  portENTER_CRITICAL(&mux_);
  tripped_ = false;
  ticks_ = 0;
  portEXIT_CRITICAL(&mux_);
}
