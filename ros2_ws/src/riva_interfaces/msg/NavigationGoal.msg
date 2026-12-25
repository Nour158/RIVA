# /riva/navigation/goal  (publishers: mission manager (Team B), RViz tools, tests)
std_msgs/Header header          # frame_id must be "map"

uint8 TYPE_WAYPOINTS = 0
uint8 TYPE_COVERAGE = 1         # lawn-mower over 'area' with 'lane_spacing_m'
uint8 TYPE_RETURN_HOME = 2
uint8 TYPE_CANCEL = 3
uint8 TYPE_TARGET_APPROACH = 4  # steer on /riva/vision/target bearing
uint8 type

geometry_msgs/Point[] waypoints # x east, y north (m); z ignored
geometry_msgs/Polygon area      # coverage area (map frame); empty = use geofence
float32 lane_spacing_m          # 0 = configured default
float32 tolerance_m             # 0 = configured default
float32 speed_m_s               # 0 = configured default
