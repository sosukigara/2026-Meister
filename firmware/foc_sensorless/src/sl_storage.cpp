#include "sl_storage.h"

#include <Preferences.h>

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>

#include "sl_config.h"

namespace sl_store {

namespace {

constexpr uint32_t kCalMagic = 0x464F4336u;  // "FOC6" (atomic blob + CRC32)

struct CalBlob {
  uint32_t magic;
  ChannelCalibration cal;
  uint32_t crc32;
};

uint32_t computeCrc32(const void* data, size_t len) {
  const auto* bytes = static_cast<const uint8_t*>(data);
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return ~crc;
}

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
  CalBlob blob{};
  const size_t expected = sizeof(CalBlob);
  const size_t got =
      (prefs.getBytesLength("cal") == expected) ? prefs.getBytes("cal", &blob, expected) : 0u;
  prefs.end();
  if (got != expected || blob.magic != kCalMagic) return false;
  const uint32_t expected_crc = computeCrc32(&blob, offsetof(CalBlob, crc32));
  if (blob.crc32 != expected_crc) return false;
  if (!validCal(blob.cal)) return false;
  out = blob.cal;
  return true;
}

bool saveChannelCalibration(int channel_id, const ChannelCalibration& in) {
  if (!validCal(in)) return false;
  CalBlob blob;
  std::memset(&blob, 0, sizeof(blob));
  blob.magic = kCalMagic;
  blob.cal = in;
  std::memset(blob.cal.reserved, 0, sizeof(blob.cal.reserved));
  blob.crc32 = computeCrc32(&blob, offsetof(CalBlob, crc32));

  char ns[16];
  makeNamespace(channel_id, ns, sizeof(ns));
  Preferences prefs;
  if (!prefs.begin(ns, false)) return false;
  const size_t written = prefs.putBytes("cal", &blob, sizeof(CalBlob));
  prefs.end();
  return written == sizeof(CalBlob);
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
