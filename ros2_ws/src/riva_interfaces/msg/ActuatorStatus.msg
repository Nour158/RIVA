# /riva/actuators/status  (publisher: P5 MCU adapter or simulator, 20 Hz)
std_msgs/Header header
uint32 last_command_seq
bool armed
bool hardware_estop             # physical E-stop chain open
bool propulsion_ok
float32 left_norm_applied
float32 right_norm_applied
float32 left_current_a          # NaN when not measured
float32 right_current_a
float32 wing_port_rad
float32 wing_stbd_rad
bool wings_locked
uint32 fault_flags
