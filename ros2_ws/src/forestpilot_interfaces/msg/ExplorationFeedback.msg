# Feedback for the exact published target and occupancy revision.
uint8 STARTED=1
uint8 REACHED=2
uint8 BLOCKED=3

std_msgs/Header header
uint64 target_id
uint64 map_revision
uint8 state
