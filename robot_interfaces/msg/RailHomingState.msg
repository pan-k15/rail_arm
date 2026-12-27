# State of the rail homing sequence. Published latched, on every change.
uint8 NOT_HOMED=0
uint8 SEEKING=1         # towards the switch, fast
uint8 BACKING_OFF=2
uint8 APPROACHING=3     # towards the switch, slow
uint8 MOVING_TO_START=4
uint8 HOMED=5
uint8 FAILED=6
std_msgs/Header header
uint8 state
bool homed
string message
