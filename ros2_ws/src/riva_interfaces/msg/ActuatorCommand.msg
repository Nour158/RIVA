# /riva/actuators/command  (ONLY publisher: riva_control safety_arbiter, 50 Hz)
# Consumers: P5 MCU adapter (physical), riva_bridge (Gazebo), riva_simulation (lite sim).
std_msgs/Header header
uint32 seq

uint8 SOURCE_NEUTRAL = 0
uint8 SOURCE_AUTO = 1
uint8 SOURCE_MANUAL = 2
uint8 SOURCE_ESTOP = 3
uint8 source

float32 left_norm               # after arbitration and ramp limits, [-1, 1]
float32 right_norm
uint16 left_esc_us              # ESC pulse width from the configured map
uint16 right_esc_us
float32 left_thrust_n_est       # ESTIMATE from the thrust map (not measured)
float32 right_thrust_n_est

float32 wing_port_rad           # NaN = no change requested
float32 wing_stbd_rad
float32 conveyor_m_s            # NaN = no change requested
