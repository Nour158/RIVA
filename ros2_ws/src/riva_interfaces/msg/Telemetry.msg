# /riva/telemetry  (publisher: telemetry aggregator, 1 Hz). Summary for the ground station.
std_msgs/Header header
float64 latitude_deg
float64 longitude_deg
float32 x_m
float32 y_m
float32 yaw_rad
float32 speed_m_s
uint8 localization_state
uint8 navigation_state
uint8 safety_state
uint8 mission_state
float32 battery_voltage_v
float32 battery_remaining_wh
string message
