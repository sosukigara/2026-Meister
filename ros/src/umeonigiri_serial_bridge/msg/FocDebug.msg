# Per-board 50 Hz debug telemetry mirroring firmware DebugStateFeedback (kFbDebug).
# board: 0=front, 1=mid, 2=rear; per-channel arrays are indexed 0=M0, 1=M1.
# All values are verbatim firmware integer units (no rescaling in the bridge).
std_msgs/Header header
uint8 board
uint8 seq
uint32 uptime_ms
uint16 loop_foc_hz_x10
uint16 rx_crc_err
uint16 tx_drop
uint8 guard_tripped
uint8 fault_code
uint16[6] as5600_stats
int16[2] vel_cmd_rps_x100
int16[2] vel_obs_rps_x100
int16[2] vq_mv
int16[2] vd_mv
int16[2] iq_cmd_ma
int16[2] id_cmd_ma
int16[2] iq_ma
int16[2] id_ma
uint16[2] ilim_ma
uint16[2] peak_ma
int16[2] integrator_ma
int16[2] outer_trim_rps_x100
int16[2] phase_err_cdeg
uint16[2] as5600_raw
uint16[2] flux_permille
int16[2] disturb_d_mv
uint16[2] theta_flux_cdeg
uint8[2] state
uint8[2] flags
uint8[2] resync_count
uint8[2] fault_reason
