# /riva/localization/status  (publisher: riva_localization, 10 Hz)
# Quality of the pose estimate published on /riva/localization/pose.
std_msgs/Header header          # stamp = time of the estimate, frame_id = "map"

uint8 STATE_INITIALIZING = 0    # no usable GNSS fix + heading yet: pose not valid
uint8 STATE_OK = 1              # GNSS and IMU healthy, estimate within limits
uint8 STATE_DEGRADED = 2        # dead reckoning (GNSS stale/rejected) or heading weak
uint8 STATE_LOST = 3            # uncertainty above limit or IMU failed: do not navigate
uint8 state

float32 position_std_m          # sqrt of the largest eigenvalue of the x-y covariance
float32 heading_std_rad
bool gnss_ok
bool imu_ok
bool velocity_valid             # true only after GNSS has been healthy long enough
float32 gnss_age_s              # time since the last ACCEPTED GNSS fix (inf if none)
float32 imu_age_s
uint32 gnss_rejected_total      # fixes rejected by the innovation gate since start
uint32 recoveries_total         # position re-initialisations after a confirmed jump
string[] reasons                # human-readable causes of a non-OK state
