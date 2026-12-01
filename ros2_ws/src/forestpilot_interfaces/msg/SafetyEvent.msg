# Emitted when the supervisor state or its set of faults changes.
std_msgs/Header header
# These values use the state constants of SafetyStatus.
uint8 previous_state
uint8 current_state
string[] unhealthy_inputs
string detail
