# /riva/mission/state  (publisher: Team B mission manager, 2 Hz and on change)
std_msgs/Header header
uint8 IDLE = 0
uint8 PREFLIGHT = 1
uint8 SEARCH = 2
uint8 APPROACH = 3
uint8 COLLECT = 4
uint8 RETURN_HOME = 5
uint8 MANUAL = 6
uint8 SAFE_STOP = 7
uint8 FAULT = 8
uint8 state
string detail
