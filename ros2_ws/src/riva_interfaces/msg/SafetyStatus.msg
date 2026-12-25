# /riva/safety/status  (publisher: riva_control safety_arbiter, 10 Hz and on change)
std_msgs/Header header

uint8 STATE_NEUTRAL = 0         # no valid source: actuators neutral
uint8 STATE_AUTO = 1
uint8 STATE_MANUAL = 2
uint8 STATE_ESTOP = 3           # latched; needs /riva/safety/reset with inputs neutral
uint8 state

bool software_estop
bool hardware_estop
bool manual_active
bool auto_command_stale
bool heartbeat_lost
string[] active_faults
