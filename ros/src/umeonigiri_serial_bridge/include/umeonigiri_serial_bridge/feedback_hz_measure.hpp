#pragma once

#include "umeonigiri_serial_bridge/comm_check.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

inline constexpr double kDefaultDurationS = 5.0;

/// Zero-command TX rate [Hz] during bidirectional health check.
inline constexpr double kCommandHz = 10.0;

struct Measurement {
  int frames = 0;
  long nbytes = 0;
  long decoded_bytes = 0;
  /// Trailing incomplete frame bytes excluded from loss count.
  long buffered_bytes = 0;
  double measured_hz = 0.0;
  double mean_ms = 0.0;
  double p95_ms = 0.0;
  double max_ms = 0.0;
  int protocol_errors = 0;
  int commands_sent = 0;

  /// Approximate lost frames in units of kMaxFrameSize.
  int LostFrames() const {
    const long unaccounted = nbytes - decoded_bytes - buffered_bytes;
    if (unaccounted <= 0) {
      return 0;
    }
    return static_cast<int>(unaccounted /
                            static_cast<long>(meister::proto::kMaxFrameSize));
  }
};

/// Measure FB_STATE arrival rate and inter-arrival latency (read-only unless with_commands=true).
/// Pass include_arm=false when a physical arm is connected to avoid commanding 0 deg.
Measurement MeasureFeedbackHz(const std::string& port, int baud, double duration_s,
                               bool with_commands, bool reset, const SerialOpener& opener,
                               bool include_arm = true);

}  // namespace umeonigiri_serial_bridge
