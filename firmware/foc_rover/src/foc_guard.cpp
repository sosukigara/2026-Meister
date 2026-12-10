#include "foc_guard.h"

#include <soc/gpio_struct.h>

#include "foc_config.h"

namespace {

FocGuard* volatile g_guard = nullptr;

}  // namespace

FocGuard::FocGuard(int enable_pin) : pin_(enable_pin) {}

void IRAM_ATTR FocGuard::onTimer() {
  FocGuard* g = g_guard;
  if (g == nullptr) return;
  portENTER_CRITICAL_ISR(&g->mux_);
  if (g->armed_ && ++g->ticks_ >= (foc_cfg::kGuardTimeoutMs / 10u)) {
    if (g->pin_ >= 0 && g->pin_ < 32) {
      GPIO.out_w1tc = (1u << g->pin_);  // active-high ENABLE; direct register clear in ISR
    }
    g->armed_ = false;
    g->tripped_ = true;
  }
  portEXIT_CRITICAL_ISR(&g->mux_);
}

void FocGuard::begin() {
  if (started_) return;
  if (pin_ >= 0 && pin_ < 32) {
    pinMode(pin_, OUTPUT);
    digitalWrite(pin_, LOW);
  }
  g_guard = this;
  timer_ = timerBegin(0, 80, true);  // 80 MHz / 80 = 1 MHz (1 us/tick)
  if (timer_ == nullptr) {
    Serial.println(F("#ERR FocGuard timerBegin failed"));
    return;
  }
  timerAttachInterrupt(timer_, &FocGuard::onTimer, true);
  timerAlarmWrite(timer_, 10000, true);  // 10 ms
  timerAlarmEnable(timer_);
  started_ = true;
}

void FocGuard::arm() {
  portENTER_CRITICAL(&mux_);
  if (!tripped_ && !armed_) {
    ticks_ = 0;
    armed_ = true;
  }
  portEXIT_CRITICAL(&mux_);
}

void FocGuard::disarm() {
  portENTER_CRITICAL(&mux_);
  armed_ = false;
  ticks_ = 0;
  portEXIT_CRITICAL(&mux_);
}

void FocGuard::feed() {
  portENTER_CRITICAL(&mux_);
  if (!tripped_) ticks_ = 0;
  portEXIT_CRITICAL(&mux_);
}

bool FocGuard::tripped() const {
  portENTER_CRITICAL(&mux_);
  const bool t = tripped_;
  portEXIT_CRITICAL(&mux_);
  return t;
}

void FocGuard::clearTrip() {
  portENTER_CRITICAL(&mux_);
  tripped_ = false;
  ticks_ = 0;
  portEXIT_CRITICAL(&mux_);
}
