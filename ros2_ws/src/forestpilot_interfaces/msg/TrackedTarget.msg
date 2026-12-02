# Acquisition time and position in the configured navigation frame.
std_msgs/Header header
# Stable identity selected explicitly by the follow mission.
uint64 target_id
# False withdraws the selected track.
bool valid
geometry_msgs/Point position
