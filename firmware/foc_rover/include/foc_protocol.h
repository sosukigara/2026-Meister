#ifndef FOC_PROTOCOL_H
#define FOC_PROTOCOL_H

#include <cstddef>
#include <cstdint>

namespace foc {

enum class Command : uint8_t {
  kNone,                 // blank line (ignored)
  kCalibrate,            // C
  kSetCurrentLimit,      // L <amps>
  kSetAlignVoltage,      // Z <volts>
  kTorque,               // T <torque>
  kVelocity,             // W <rev/s>
  kAngle,                // A <rad>
  kOpenLoop,             // O <rev/s>
  kDiagnose,             // D
  kProbeCurrent,         // I (per-phase 2:1 current split probe)
  kSetPolePairs,         // P <pairs>
  kSetOpenLoopVoltage,   // V <volts>
  kSelectChannel,        // M <0|1>
  kStop,                 // S (stops both channels)
  kRole,                 // R (prints #ROLE <role> for per-board wiring verification)
  kHelp,                 // ?
  kError
};

struct Request {
  Command cmd = Command::kError;
  float arg = 0.0f;
  bool has_arg = false;
};

// Blank lines return kNone so readStringUntil() timeouts don't spam errors.
Request classify(const char* line);

constexpr size_t kCsvRowCap = 104;

constexpr char kCsvHeader[] =
    "#t_s,ch,mech_rad,vel_rps,iq_a,mode,id_a,vq_v,vd_v";

// Returns the full untruncated length (snprintf semantics).
size_t formatCsvRow(char* out, size_t cap, float t_s, uint8_t ch, float mech_rad,
                    float vel_rps, float iq, uint8_t mode, float id, float vq, float vd);

size_t csvFieldCount(const char* row, size_t len);

}  // namespace foc

#endif  // FOC_PROTOCOL_H
