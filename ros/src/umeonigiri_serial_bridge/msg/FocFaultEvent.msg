# Event-driven fault frame mirroring firmware FaultEvent (kFbFaultEvent).
# board: 0=front, 1=mid, 2=rear; ch: 0=M0, 1=M1.
std_msgs/Header header
uint8 board
uint8 ch
uint8 fault_code
uint16 peak_ma
uint16 vin_mv
uint32 uptime_ms
