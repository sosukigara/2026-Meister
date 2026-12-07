#ifndef SL_CACHING_CURRENT_SENSE_H
#define SL_CACHING_CURRENT_SENSE_H

#include <SimpleFOC.h>

// Eliminates duplicate ADC reads inside a single loopFOC() tick:
// ActiveFluxOrtegaSensor::update() and BLDCMotor::loopFOC() both call getPhaseCurrents();
// caching per tick cuts analogRead() calls in half (4 -> 2 per channel) with zero extra lag.
class CachingInlineCurrentSense : public InlineCurrentSense {
 public:
  using InlineCurrentSense::InlineCurrentSense;

  void setCachingEnabled(bool en) {
    caching_enabled_ = en;
    cache_valid_ = false;
  }

  void invalidateCache() { cache_valid_ = false; }

  PhaseCurrent_s getPhaseCurrents() override {
    if (caching_enabled_ && cache_valid_) {
      return cached_;
    }
    cached_ = InlineCurrentSense::getPhaseCurrents();
    cache_valid_ = caching_enabled_;
    return cached_;
  }

  PhaseCurrent_s lastPhaseCurrents() const { return cached_; }

 private:
  bool caching_enabled_ = false;
  bool cache_valid_ = false;
  PhaseCurrent_s cached_{0.0f, 0.0f, 0.0f};
};

#endif  // SL_CACHING_CURRENT_SENSE_H
