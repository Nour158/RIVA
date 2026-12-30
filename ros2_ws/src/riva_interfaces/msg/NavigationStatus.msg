# /riva/navigation/status  (publisher: riva_navigation, 10 Hz)
std_msgs/Header header

uint8 STATE_IDLE = 0
uint8 STATE_NAVIGATING = 1
uint8 STATE_COVERAGE = 2
uint8 STATE_APPROACH_TARGET = 3
uint8 STATE_TARGET_LOST = 4
uint8 STATE_RETURN_HOME = 5
uint8 STATE_HOLD_OBSTACLE = 6
uint8 STATE_BLOCKED = 7
uint8 STATE_GEOFENCE_STOP = 8
uint8 STATE_MANUAL = 9          # paused while manual control is active
uint8 STATE_LOCALIZATION_HOLD = 10
uint8 STATE_COMPLETED = 11
uint8 STATE_CANCELLED = 12
uint8 STATE_REJECTED = 13       # last goal refused (see reason)
uint8 state

uint32 waypoint_index
uint32 waypoint_count
float32 distance_to_waypoint_m
float32 cross_track_error_m
float32 desired_heading_rad
float32 desired_speed_m_s
float32 boundary_margin_m       # signed distance to the geofence (negative = outside)
float32 nearest_obstacle_m      # inf when none in the forward corridor
string reason
