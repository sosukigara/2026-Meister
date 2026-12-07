#include "sl_storage.h"

#include <Preferences.h>

#include <cmath>
#include <cstdio>

#include "sl_config.h"

namespace sl_store {

namespace {

constexpr uint32_t kCalMagic = 0x464F4335u;  // "FOC5"

void makeNamespace(int channel_id, char* buf, size_t len) {
  std::snprintf(buf, len, "foc_ch%d", channel_id == 1 ? 1 : 0);
}

bool validCal(const ChannelCalibration& c) {
  return c.pole_pairs >= 1 && c.pole_pairs <= 50 &&
         std::isfinite(c.r_ph_ohms) && c.r_ph_ohms > 0.01f && c.r_ph_ohms <= 20.0f &&
         std::isfinite(c.ld_h) && c.ld_h > 1e-6f && c.ld_h <= 0.1f &&
         std::isfinite(c.lq_h) && c.lq_h > 1e-6f && c.lq_h <= 0.1f &&
         std::isfinite(c.kv_rating) && c.kv_rating >= 5.0f && c.kv_rating <= 5000.0f &&
         std::isfinite(c.v_deadtime_v) && c.v_deadtime_v >= 0.0f && c.v_deadtime_v <= 0.6f &&
         std::isfinite(c.ortega_gain_rad_s) && c.ortega_gain_rad_s >= 100.0f &&
         c.ortega_gain_rad_s <= 5000.0f &&
         std::isfinite(c.current_limit_a) && c.current_limit_a >= sl_cfg::kCurrentLimitMinA &&
         c.current_limit_a <= sl_cfg::kCurrentLimitMaxA &&
         std::isfinite(c.voltage_limit_v) && c.voltage_limit_v >= sl_cfg::kVoltageLimitMinV &&
         c.voltage_limit_v <= sl_cfg::kVoltageLimitMaxV &&
         std::isfinite(c.openloop_current_a) && c.openloop_current_a >= sl_cfg::kOpenLoopCurrentMinA &&
         c.openloop_current_a <= sl_cfg::kOpenLoopCurrentMaxA &&
         std::isfinite(c.max_bus_current_a) && c.max_bus_current_a >= sl_cfg::kMaxBusCurrentMinA &&
         c.max_bus_current_a <= sl_cfg::kMaxBusCurrentMaxA;
}

}  // namespace

bool loadChannelCalibration(int channel_id, ChannelCalibration& out) {
  char ns[16];
  makeNamespace(channel_id, ns, sizeof(ns));
  Preferences prefs;
  if (!prefs.begin(ns, true)) return false;
  const uint32_t magic = prefs.getUInt("magic", 0u);
  if (magic != kCalMagic) {
    prefs.end();
    return false;
  }
  ChannelCalibration tmp;
  tmp.pole_pairs = prefs.getInt("pp", out.pole_pairs);
  tmp.r_ph_ohms = prefs.getFloat("r_ph", out.r_ph_ohms);
  tmp.ld_h = prefs.getFloat("ld_h", out.ld_h);
  tmp.lq_h = prefs.getFloat("lq_h", out.lq_h);
  tmp.kv_rating = prefs.getFloat("kv", out.kv_rating);
  tmp.v_deadtime_v = prefs.getFloat("v_dt", out.v_deadtime_v);
  tmp.ortega_gain_rad_s = prefs.getFloat("ortega", out.ortega_gain_rad_s);
  tmp.current_limit_a = prefs.getFloat("i_lim", out.current_limit_a);
  tmp.voltage_limit_v = prefs.getFloat("v_lim", out.voltage_limit_v);
  tmp.openloop_current_a = prefs.getFloat("ol_i", out.openloop_current_a);
  tmp.max_bus_current_a = prefs.getFloat("i_bus", out.max_bus_current_a);
  tmp.invert_wheel = prefs.getBool("inv_w", out.invert_wheel);
  prefs.end();
  if (!validCal(tmp)) return false;
  out = tmp;
  return true;
}

bool saveChannelCalibration(int channel_id, const ChannelCalibration& in) {
  if (!validCal(in)) return false;
  char ns[16];
  makeNamespace(channel_id, ns, sizeof(ns));
  Preferences prefs;
  if (!prefs.begin(ns, false)) return false;
  prefs.putUInt("magic", kCalMagic);
  prefs.putInt("pp", in.pole_pairs);
  prefs.putFloat("r_ph", in.r_ph_ohms);
  prefs.putFloat("ld_h", in.ld_h);
  prefs.putFloat("lq_h", in.lq_h);
  prefs.putFloat("kv", in.kv_rating);
  prefs.putFloat("v_dt", in.v_deadtime_v);
  prefs.putFloat("ortega", in.ortega_gain_rad_s);
  prefs.putFloat("i_lim", in.current_limit_a);
  prefs.putFloat("v_lim", in.voltage_limit_v);
  prefs.putFloat("ol_i", in.openloop_current_a);
  prefs.putFloat("i_bus", in.max_bus_current_a);
  prefs.putBool("inv_w", in.invert_wheel);
  prefs.end();
  return true;
}

bool clearChannelCalibration(int channel_id) {
  char ns[16];
  makeNamespace(channel_id, ns, sizeof(ns));
  Preferences prefs;
  if (!prefs.begin(ns, false)) return false;
  const bool ok = prefs.clear();
  prefs.end();
  return ok;
}

}  // namespace sl_store
