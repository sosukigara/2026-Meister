#ifndef SL_STORAGE_H
#define SL_STORAGE_H

#include <cstdint>

namespace sl_store {

struct ChannelCalibration {
  int pole_pairs = 20;
  float r_ph_ohms = 0.074f;
  float ld_h = 0.0000450f;
  float lq_h = 0.0000722f;
  float kv_rating = 90.0f;
  float v_deadtime_v = 0.20f;
  float ortega_gain_rad_s = 1200.0f;
  float current_limit_a = 2.0f;
  float voltage_limit_v = 5.5f;
  float openloop_current_a = 1.5f;
  float max_bus_current_a = 2.5f;
  bool invert_wheel = true;
  uint8_t reserved[3] = {0, 0, 0};
};

bool loadChannelCalibration(int channel_id, ChannelCalibration& out);
bool saveChannelCalibration(int channel_id, const ChannelCalibration& in);
bool clearChannelCalibration(int channel_id);

}  // namespace sl_store

#endif  // SL_STORAGE_H
