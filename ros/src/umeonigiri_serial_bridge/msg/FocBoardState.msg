# Per-board 100 Hz telemetry mirroring firmware DualStateFeedback (kFbDualState).
# board: 0=front, 1=mid, 2=rear; channel index 0=M0, 1=M1.
# All values are verbatim firmware integer units (no rescaling in the bridge).
std_msgs/Header header
uint8 board
uint8 seq
int32[2] wheel_mrad
int16[2] vel_rps_x100
int16[2] iq_ma
int16[2] id_ma
uint8[2] st_flags
uint16 vin_mv
uint16 ibus_ma
uint8 thermal_pct
uint8 fault_code
uint8 rx_crc_err
