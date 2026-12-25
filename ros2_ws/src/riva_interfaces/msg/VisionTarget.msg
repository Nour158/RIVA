# /riva/vision/target  (publisher: Team B vision, >= 5 Hz while tracking)
std_msgs/Header header          # stamp = image capture time, frame_id = "base_link"
bool detected
float32 bearing_rad             # target direction relative to the bow, +left (REP-103)
float32 range_m                 # NaN when unknown (monocular)
float32 confidence              # 0..1
uint32 track_id
string label
