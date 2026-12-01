uint8 MISSING=0
uint8 VALID=1
uint8 INVALID=2
uint8 STALE=3

# Stamp of this report in the producer's ROS clock domain.
std_msgs/Header header
# Required input name. The last accepted sample is zero until one is received.
string input_name
uint8 state
builtin_interfaces/Time last_valid_stamp
string detail
