# /riva/control/motor_request        (publisher: riva_control motion controller, 20 Hz)
# /riva/manual/motor_request         (publisher: manual input node / RC adapter, 20 Hz)
# Normalised request only: the safety arbiter decides what is sent to the actuators.
std_msgs/Header header

uint8 SOURCE_AUTO = 0
uint8 SOURCE_MANUAL = 1
uint8 source

bool valid                      # false = explicit neutral request
float32 left                    # normalised port thruster command, [-1, 1] (+ = forward)
float32 right                   # normalised starboard thruster command, [-1, 1]
float32 left_thrust_n_est       # thrust ESTIMATED from the configured (uncalibrated) map
float32 right_thrust_n_est
