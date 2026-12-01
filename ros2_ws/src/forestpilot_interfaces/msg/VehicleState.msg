uint8 MODE_UNKNOWN=0
uint8 MODE_MANUAL=1
uint8 MODE_HOLD=2
uint8 MODE_OFFBOARD=3
uint8 MODE_LAND=4
uint8 MODE_RETURN=5
uint8 MODE_OTHER=6

# Timestamp of the latest state report in the adapter's ROS clock domain.
std_msgs/Header header
bool connected
bool armed
bool failsafe
uint8 mode
