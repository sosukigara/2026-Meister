# Command actually written to a FOC board (kCmdDualVel).
# board: 0=front, 1=mid, 2=rear; m_rps_x100: motor-side rps x100 for M0/M1.
std_msgs/Header header
uint8 board
uint8 seq
int16[2] m_rps_x100
uint8 flags
