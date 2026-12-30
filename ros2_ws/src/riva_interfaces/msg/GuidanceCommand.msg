# /riva/navigation/guidance  (publisher: riva_navigation, 10 Hz; consumer: riva_control)
# What the vessel should do next. Units SI, heading in the ENU map frame.
std_msgs/Header header

uint8 MODE_IDLE = 0             # no request: controller outputs neutral
uint8 MODE_HEADING = 1          # hold desired_heading_rad at desired_speed_m_s
uint8 MODE_HOLD = 2             # stop propulsion (obstacle stop, geofence stop, blocked)
uint8 mode

float32 desired_heading_rad     # ENU yaw, counter-clockwise from east, [-pi, pi)
float32 desired_speed_m_s       # requested surge speed over water, >= 0
string reason
