uint8 UNKNOWN=0
uint8 NORMAL=1
uint8 DEGRADED=2
uint8 STOP_REQUESTED=3
uint8 EMERGENCY=4
uint8 RECOVERY_PENDING=5

std_msgs/Header header
uint8 state
# Configured sensor and localization health. State and unhealthy_inputs also cover navigation when enabled.
bool inputs_healthy
string[] unhealthy_inputs
string detail
