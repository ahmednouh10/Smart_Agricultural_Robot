# /safety/status, 50 Hz, published by safety_supervisor (greenhouse_bt). Flags come from the GreenhouseRobotSystem GPIO state
# interfaces esp32/<flag> via /dynamic_joint_states (board B1). healthy = the AND the BT condition SystemHealthy checks.
std_msgs/Header header
bool healthy
bool estop
bool link_ok
bool watchdog
bool fault
bool enabled
bool position_valid_arm
bool position_valid_steer
bool homing
bool controllers_ok
bool clock_ok
uint16 fault_code
float32 battery_v          # NaN if unknown
string reason              # first failing condition, empty when healthy
