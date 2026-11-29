#pragma once

#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {

inline constexpr double kDefaultTimeoutS = 2.0;

/// Zero/stop command frames for comm check (no actuator motion).
std::vector<std::vector<uint8_t>> NeutralCommandFrames();

struct CheckStep {
  std::string name;
  std::string detail;
};

struct CheckResult {
  std::vector<CheckStep> steps;
  std::string note;
};

class CommError : public std::runtime_error {
 public:
  explicit CommError(const std::string& what) : std::runtime_error(what) {}
};

/// Serial port opener (non-owning deleter allowed for stack-allocated test doubles).
using SerialOpener = std::function<std::shared_ptr<SerialIo>(const std::string&, int)>;

/// Run uplink / downlink / err_flag checks (pass reset=true to clear latched ESP32 rxErrorCount_).
CheckResult RunCommCheck(const std::string& port, int baud, double timeout_s, bool reset,
                         const SerialOpener& opener);

}  // namespace umeonigiri_serial_bridge
