#ifndef SL_FAULT_MAP_H
#define SL_FAULT_MAP_H

#include <cstdint>

#include "sl_protocol.h"
#include "sl_state_machine.h"

namespace sl_ctrl {

inline uint8_t faultCodeForReason(FaultReason reason) {
  switch (reason) {
    case FaultReason::STARTUP_TIMEOUT: return sl_proto::kFaultWatchdog;
    case FaultReason::STALL_MAX_RESYNC: return sl_proto::kFaultStall;
    case FaultReason::EXTERNAL_FAULT: return sl_proto::kFaultExternal;
    case FaultReason::NONE: return sl_proto::kFaultExternal;
  }
  return sl_proto::kFaultExternal;
}

}  // namespace sl_ctrl

#endif  // SL_FAULT_MAP_H
