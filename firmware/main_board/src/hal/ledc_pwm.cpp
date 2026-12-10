#ifdef ARDUINO

#include "hal/ledc_pwm.h"

#include <Arduino.h>

namespace meister {
namespace hal {
namespace ledc {
namespace {

uint16_t gAttached = 0;
uint16_t gFailed = 0;

#ifdef SOC_GPIO_PIN_COUNT
constexpr size_t kMaxPins = SOC_GPIO_PIN_COUNT;
#else
constexpr size_t kMaxPins = 48;
#endif

#if defined(SOC_LEDC_TIMER_BIT_WIDTH)
constexpr uint8_t kMaxResolutionBits = SOC_LEDC_TIMER_BIT_WIDTH;
#elif defined(SOC_LEDC_TIMER_BIT_WIDE_NUM)
constexpr uint8_t kMaxResolutionBits = SOC_LEDC_TIMER_BIT_WIDE_NUM;
#else
constexpr uint8_t kMaxResolutionBits = 20;
#endif

uint8_t gShiftOfPin[kMaxPins] = {};

uint8_t ClampResolution(uint8_t resolutionBits) {
  return resolutionBits > kMaxResolutionBits ? kMaxResolutionBits : resolutionBits;
}

#if ESP_ARDUINO_VERSION_MAJOR < 3
#ifdef SOC_LEDC_CHANNEL_NUM
constexpr uint8_t kMaxChannels = SOC_LEDC_CHANNEL_NUM;
#else
constexpr uint8_t kMaxChannels = 16;
#endif

int8_t gChannelOfPin[kMaxPins];
bool gChannelsInitialized = false;
uint8_t gNextChannel = 0;

void EnsureChannelsInitialized() {
  if (gChannelsInitialized) {
    return;
  }
  for (size_t i = 0; i < kMaxPins; ++i) {
    gChannelOfPin[i] = -1;
  }
  gChannelsInitialized = true;
}
#endif

}  // namespace

bool attach(uint8_t pin, uint32_t freq, uint8_t resolutionBits) {
  if (freq == 0 || resolutionBits == 0 || resolutionBits > 20) {
    ++gFailed;
    return false;
  }
  const uint8_t clampedBits = ClampResolution(resolutionBits);
  const uint8_t shift = static_cast<uint8_t>(resolutionBits - clampedBits);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  const bool ok = ::ledcAttach(pin, freq, clampedBits);
#else
  EnsureChannelsInitialized();
  bool ok = false;
  if (pin < kMaxPins) {
    uint8_t ch = 0;
    bool reuse = false;
    if (gChannelOfPin[pin] >= 0) {
      ch = static_cast<uint8_t>(gChannelOfPin[pin]);
      reuse = true;
    } else if (gNextChannel < kMaxChannels) {
      ch = gNextChannel;
    } else {
      ++gFailed;
      return false;
    }
    if (::ledcSetup(ch, freq, clampedBits) != 0.0) {
      ::ledcAttachPin(pin, ch);
      gChannelOfPin[pin] = static_cast<int8_t>(ch);
      if (!reuse) {
        ++gNextChannel;
      }
      ok = true;
    }
  }
#endif
  if (ok) {
    if (pin < kMaxPins) {
      gShiftOfPin[pin] = shift;
    }
    ++gAttached;
  } else {
    ++gFailed;
  }
  return ok;
}

uint16_t attached_count() { return gAttached; }
uint16_t failed_count() { return gFailed; }

void write(uint8_t pin, uint32_t duty) {
  const uint32_t scaledDuty = (pin < kMaxPins) ? (duty >> gShiftOfPin[pin]) : duty;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ::ledcWrite(pin, scaledDuty);
#else
  EnsureChannelsInitialized();
  if (pin < kMaxPins && gChannelOfPin[pin] >= 0) {
    ::ledcWrite(static_cast<uint8_t>(gChannelOfPin[pin]), scaledDuty);
  }
#endif
}

}  // namespace ledc
}  // namespace hal
}  // namespace meister

#endif  // ARDUINO
